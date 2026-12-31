# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# LVGL 9.6.0 decodes compressed fonts with one decoder state for the whole
# program.
#
# src/font/fmt_txt/lv_font_fmt_txt.c keeps its RLE decoder's input pointer,
# bit position and run state in one global (`font_rle`,
# LV_GLOBAL_DEFAULT()->font_fmt_rle), and rle_init() and rle_next() change it
# with no lock. The firmware draws with two software draw units
# (CONFIG_LV_DRAW_SW_DRAW_UNIT_CNT=2 with CONFIG_LV_OS_FREERTOS), each on its
# own thread, and the subtitle band decodes glyphs on the video task, so two
# glyphs decoded at once take each other's input and position mid-glyph: both
# come out wrong, and a decode can read past the font's bitmap (18 bytes past
# the Noto Sans SC font's under AddressSanitizer on the host). Only compressed
# fonts reach the decoder: the Noto Sans SC caption font
# (CONFIG_MUSE_CJK_FONT_NOTO selects LV_USE_FONT_COMPRESSED).
#
# So the build compiles a copy of that file with upstream's fix,
# lvgl/lvgl#10976 (feafb9e, on master after 9.6.0): each decompress() keeps
# its decoder state on its own stack and passes it down. Upstream made it on
# top of #10975, which bounds a loaded font's reads by its stored length
# (fonts in C arrays, like the firmware's, have no length and keep reading as
# before), so the edit here is #10976's on 9.6.0's file, without the length.
# With it, lvgl/lvgl#10835 (f96a9ae), 9.6.0's file's next upstream change:
# get_bits() reads a second byte only when the bits run into it, not when they
# end on the first byte's last bit, which read one byte past a glyph's data
# (past the whole bitmap at the last glyph). The decoded pixels are the same.
# And one of ours, which upstream's master doesn't have: decompress() wrote
# through its two line buffers without checking lv_malloc() gave them, so a
# glyph decoded with no memory left for them (the subtitle band decodes the
# words a phone sends) was a NULL write. Now it writes nothing and the glyph
# has no bitmap: LVGL draws none, as for any glyph whose bitmap it can't get.
#
# Only lvgl__lvgl, the lvgl/lvgl component, gets the fixed copy:
# cmake/lvgl_component.cmake stops a build whose LVGL is in another component.
#
# LVGL must be 9.6.0, each edit must match its expected number of times and
# the copy must have the sha256 below, or the build stops. On an LVGL version
# bump, check whether the release has both fixes (then drop this file) or
# re-derive the edits and the hash. tests/test_lvgl_font_fix.py runs the edits
# on 9.6.0's file (tests/vectors/lvgl/font_fmt_txt_9.6.0.c), and
# tests/test_cjk_noto_compressed.py decodes the Noto font with the copy on two
# threads at once, and with an allocator that fails.

set(MUSE_LVGL_FONT_FIX_VERSION "9.6.0")
# sha256 of the fixed copy: 9.6.0's lv_font_fmt_txt.c with the edits below.
set(MUSE_LVGL_FONT_FIX_SHA256 "c5244a0a04877f251e120a81aecaa4b11e99793ffac79e07451d3438e4b184ff")
# The file the fixed copy is compiled for, from the root of LVGL's tree.
set(MUSE_LVGL_FONT_FIX_SOURCE src/font/fmt_txt/lv_font_fmt_txt.c)
set(MUSE_LVGL_FONT_FIX_FILE "${CMAKE_CURRENT_LIST_FILE}")

# Replaces every `old` in the variable `code_var` names with `new`, and stops
# unless there were `want` of them.
function(muse_lvgl_font_fix_edit code_var want old new)
    string(LENGTH "${${code_var}}" whole)
    string(REPLACE "${old}" "" without "${${code_var}}")
    string(LENGTH "${without}" rest)
    string(LENGTH "${old}" size)
    math(EXPR n "(${whole} - ${rest}) / ${size}")
    if(NOT n EQUAL want)
        string(REGEX REPLACE "\n.*" "" first "${old}")
        message(FATAL_ERROR
            "LVGL font fix: `${first}` found ${n} times in lv_font_fmt_txt.c, not ${want}. Upstream changed it "
            "(or fixed it): re-check the file and update or drop cmake/lvgl_font_fix.cmake (esp32/AGENTS.md, "
            "Configuration gotchas).")
    endif()
    string(REPLACE "${old}" "${new}" text "${${code_var}}")
    set(${code_var} "${text}" PARENT_SCOPE)
endfunction()

# Rewrites lv_font_fmt_txt.c's text (code) into out_var. Pure CMake, so the
# host test runs it with `cmake -P`.
function(muse_lvgl_font_fix_text code out_var)
    # #10976: the decoder's state is decompress()'s own, passed down.
    muse_lvgl_font_fix_edit(code 1 [=[
 *      DEFINES
 *********************/
#if LV_USE_FONT_COMPRESSED
    #define font_rle LV_GLOBAL_DEFAULT()->font_fmt_rle
#endif /*LV_USE_FONT_COMPRESSED*/
]=] [=[
 *      DEFINES
 *********************/
]=])
    muse_lvgl_font_fix_edit(code 1 [=[
    static inline void decompress_line(uint8_t * out, int32_t w);
    static inline uint8_t get_bits(const uint8_t * in, uint32_t bit_pos, uint8_t len);
    static inline void rle_init(const uint8_t * in,  uint8_t bpp);
    static inline uint8_t rle_next(void);
]=] [=[
    static inline void decompress_line(lv_font_fmt_rle_t * rle, uint8_t * out, int32_t w);
    static inline uint8_t get_bits(const uint8_t * in, uint32_t bit_pos, uint8_t len);
    static inline void rle_init(lv_font_fmt_rle_t * rle, const uint8_t * in,  uint8_t bpp);
    static inline uint8_t rle_next(lv_font_fmt_rle_t * rle);
]=])
    muse_lvgl_font_fix_edit(code 1 [=[
    rle_init(in, bpp);
]=] [=[
    lv_font_fmt_rle_t rle;
    rle_init(&rle, in, bpp);
]=])
    muse_lvgl_font_fix_edit(code 2 "decompress_line(line_buf1, w);" "decompress_line(&rle, line_buf1, w);")
    muse_lvgl_font_fix_edit(code 1 "decompress_line(line_buf2, w);" "decompress_line(&rle, line_buf2, w);")
    muse_lvgl_font_fix_edit(code 1 [=[
 * Decompress one line. Store one pixel per byte
 * @param out output buffer
 * @param w width of the line in pixel count
 */
static inline void decompress_line(uint8_t * out, int32_t w)
{
    LV_ASSERT(out != NULL);
    int32_t i;
    for(i = 0; i < w; i++) {
        out[i] = rle_next();
    }
}
]=] [=[
 * Decompress one line. Store one pixel per byte
 * @param rle the RLE decoder state, owned by the caller
 * @param out output buffer
 * @param w width of the line in pixel count
 */
static inline void decompress_line(lv_font_fmt_rle_t * rle, uint8_t * out, int32_t w)
{
    LV_ASSERT(out != NULL);
    int32_t i;
    for(i = 0; i < w; i++) {
        out[i] = rle_next(rle);
    }
}
]=])
    muse_lvgl_font_fix_edit(code 1 [=[
static inline void rle_init(const uint8_t * in,  uint8_t bpp)
{
    LV_ASSERT(in != NULL);
    lv_font_fmt_rle_t * rle = &font_rle;
]=] [=[
static inline void rle_init(lv_font_fmt_rle_t * rle, const uint8_t * in,  uint8_t bpp)
{
    LV_ASSERT(in != NULL);
]=])
    muse_lvgl_font_fix_edit(code 1 [=[
static inline uint8_t rle_next(void)
{
    uint8_t v = 0;
    uint8_t ret = 0;
    lv_font_fmt_rle_t * rle = &font_rle;
]=] [=[
static inline uint8_t rle_next(lv_font_fmt_rle_t * rle)
{
    uint8_t v = 0;
    uint8_t ret = 0;
]=])
    # #10835: no second byte for bits that end on the first byte's last bit.
    muse_lvgl_font_fix_edit(code 1 "    if(bit_pos + len >= 8) {\n" "    if(bit_pos + len > 8) {\n")
    # Ours (upstream's master still has it): decompress() wrote a glyph's rows through its two line
    # buffers without checking lv_malloc() got them, so no memory for them was a NULL write. Now it
    # writes nothing and the glyph has no bitmap: LVGL draws none, as for any glyph whose bitmap it
    # can't get ("Couldn't get the bitmap of a glyph"), and the subtitle band skips it.
    muse_lvgl_font_fix_edit(code 1
        "    static void decompress(const uint8_t * in, uint8_t * out, int32_t w, int32_t h, uint8_t bpp, bool prefilter);\n"
        "    static bool decompress(const uint8_t * in, uint8_t * out, int32_t w, int32_t h, uint8_t bpp, bool prefilter);\n")
    muse_lvgl_font_fix_edit(code 1 [=[
        decompress(bitmap_in, bitmap_out, gdsc->box_w, gdsc->box_h,
                   (uint8_t)fdsc->bpp, prefilter);
        glyph_bitmap_release(fdsc);
]=] [=[
        bool decoded = decompress(bitmap_in, bitmap_out, gdsc->box_w, gdsc->box_h,
                                  (uint8_t)fdsc->bpp, prefilter);
        glyph_bitmap_release(fdsc);
        if(!decoded) return NULL;
]=])
    muse_lvgl_font_fix_edit(code 1 [=[
 * @param prefilter true: the lines are XORed
 */
static void decompress(const uint8_t * in, uint8_t * out, int32_t w, int32_t h, uint8_t bpp, bool prefilter)
]=] [=[
 * @param prefilter true: the lines are XORed
 * @return false, with nothing written to `out`, if `bpp` isn't handled or there's no memory for the line buffers
 */
static bool decompress(const uint8_t * in, uint8_t * out, int32_t w, int32_t h, uint8_t bpp, bool prefilter)
]=])
    muse_lvgl_font_fix_edit(code 1 [=[
            LV_LOG_WARN("%d bpp is not handled", bpp);
            return;
]=] [=[
            LV_LOG_WARN("%d bpp is not handled", bpp);
            return false;
]=])
    muse_lvgl_font_fix_edit(code 1 [=[
    lv_free(line_buf1);
    lv_free(line_buf2);
}
]=] [=[
    lv_free(line_buf1);
    lv_free(line_buf2);
    return true;
}
]=])
    muse_lvgl_font_fix_edit(code 1 [=[
    if(prefilter) {
        line_buf2 = lv_malloc(w);
    }

]=] [=[
    if(prefilter) {
        line_buf2 = lv_malloc(w);
    }

    if(line_buf1 == NULL || (prefilter && line_buf2 == NULL)) {
        lv_free(line_buf1);
        lv_free(line_buf2);
        return false;
    }

]=])
    set(${out_var} "${code}" PARENT_SCOPE)
endfunction()

# LVGL's version from the root of its tree (`lvgl_dir`), "" when unknown.
# 9.6 moved the defines to include/lvgl/lv_version.h; the root file only
# forwards to it.
function(muse_lvgl_font_fix_version lvgl_dir out_var)
    set(ver "")
    foreach(f "${lvgl_dir}/include/lvgl/lv_version.h" "${lvgl_dir}/lv_version.h")
        if(ver STREQUAL "" AND EXISTS "${f}")
            file(STRINGS "${f}" lines REGEX "define LVGL_VERSION_(MAJOR|MINOR|PATCH) ")
            if(lines MATCHES "MAJOR +([0-9]+).*MINOR +([0-9]+).*PATCH +([0-9]+)")
                set(ver "${CMAKE_MATCH_1}.${CMAKE_MATCH_2}.${CMAKE_MATCH_3}")
            endif()
        endif()
    endforeach()
    set(${out_var} "${ver}" PARENT_SCOPE)
endfunction()

# Writes the fixed copy of MUSE_LVGL_FONT_FIX_SOURCE (LVGL's tree at
# `lvgl_dir`) under `dir` and hands back its path. Shared by the firmware build
# below, the simulator (simulator/CMakeLists.txt) and the host test.
function(muse_lvgl_font_fix_file lvgl_dir dir out_var)
    muse_lvgl_font_fix_version("${lvgl_dir}" ver)
    if(NOT ver STREQUAL MUSE_LVGL_FONT_FIX_VERSION)
        message(FATAL_ERROR
            "LVGL is '${ver}', the font decoder fix was made for ${MUSE_LVGL_FONT_FIX_VERSION}: re-check "
            "lv_font_fmt_txt.c and update or drop cmake/lvgl_font_fix.cmake (esp32/AGENTS.md, Configuration gotchas).")
    endif()
    set(src "${lvgl_dir}/${MUSE_LVGL_FONT_FIX_SOURCE}")
    if(NOT EXISTS "${src}")
        message(FATAL_ERROR "LVGL font fix: LVGL ${ver} has no ${src}: update cmake/lvgl_font_fix.cmake.")
    endif()
    file(READ "${src}" code)
    muse_lvgl_font_fix_text("${code}" code)
    string(SHA256 fixed_sha "${code}")
    if(NOT fixed_sha STREQUAL MUSE_LVGL_FONT_FIX_SHA256)
        message(FATAL_ERROR
            "LVGL font fix: the fixed copy of ${src} isn't the one this fix was made for: sha256 ${fixed_sha}. "
            "Re-check lv_font_fmt_txt.c and cmake/lvgl_font_fix.cmake (esp32/AGENTS.md, Configuration gotchas).")
    endif()
    # At the original's path under `dir`, so the copy's relative includes,
    # tried first beside it, stay in `dir` and fall back to LVGL's tree.
    set(out "${dir}/${MUSE_LVGL_FONT_FIX_SOURCE}")
    get_filename_component(parent "${out}" DIRECTORY)
    file(MAKE_DIRECTORY "${parent}")
    set(previous "")
    if(EXISTS "${out}")
        file(READ "${out}" previous)
    endif()
    if(NOT previous STREQUAL code)
        file(WRITE "${out}" "${code}")   # unchanged, it isn't rebuilt
    endif()
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${src}" "${MUSE_LVGL_FONT_FIX_FILE}")
    set(${out_var} "${out}" PARENT_SCOPE)
endfunction()

# Swaps the fixed copy (`fixed`, from muse_lvgl_font_fix_file()) into a
# target's sources, in place of LVGL's own under `lvgl_dir`, whose directory
# the copy still includes from.
function(muse_lvgl_font_fix_target target fixed lvgl_dir)
    get_target_property(srcs ${target} SOURCES)
    string(REPLACE "." "\\." pattern "${MUSE_LVGL_FONT_FIX_SOURCE}")
    set(new_srcs "")
    set(swapped 0)
    foreach(s IN LISTS srcs)
        if(s MATCHES "(^|/)${pattern}$")
            list(APPEND new_srcs "${fixed}")
            math(EXPR swapped "${swapped} + 1")
        else()
            list(APPEND new_srcs "${s}")
        endif()
    endforeach()
    if(NOT swapped EQUAL 1)
        message(FATAL_ERROR "LVGL font fix: ${MUSE_LVGL_FONT_FIX_SOURCE} isn't in ${target}'s sources once "
                            "(${swapped}): update cmake/lvgl_font_fix.cmake.")
    endif()
    set_property(TARGET ${target} PROPERTY SOURCES ${new_srcs})
    # The copy is compiled outside LVGL's tree, so its own relative includes
    # need the original's directory, in the directory scope that compiles the
    # target.
    get_filename_component(src_dir "${lvgl_dir}/${MUSE_LVGL_FONT_FIX_SOURCE}" DIRECTORY)
    set_source_files_properties("${fixed}" TARGET_DIRECTORY ${target} PROPERTIES INCLUDE_DIRECTORIES "${src_dir}")
endfunction()

# In an ESP-IDF project build (after project()): compile the fixed copy in
# LVGL's library, when the build has LVGL at all (cmake/lvgl_component.cmake
# has stopped a build whose LVGL is another component). The host tests include
# this file with `cmake -P` or call the functions above themselves, as the
# simulator does, so none of them reaches here.
if(NOT CMAKE_SCRIPT_MODE_FILE AND COMMAND idf_build_get_property)
    idf_build_get_property(_muse_lvgl_ff_components BUILD_COMPONENTS)
    if(lvgl__lvgl IN_LIST _muse_lvgl_ff_components)
        idf_component_get_property(_muse_lvgl_ff_lib lvgl__lvgl COMPONENT_LIB)
        idf_component_get_property(_muse_lvgl_ff_dir lvgl__lvgl COMPONENT_DIR)
        muse_lvgl_font_fix_file("${_muse_lvgl_ff_dir}" "${CMAKE_BINARY_DIR}/lvgl_font_fix" _muse_lvgl_ff_fixed)
        muse_lvgl_font_fix_target(${_muse_lvgl_ff_lib} "${_muse_lvgl_ff_fixed}" "${_muse_lvgl_ff_dir}")
        message(STATUS "LVGL ${MUSE_LVGL_FONT_FIX_VERSION}: each compressed glyph decoded with its own RLE state "
                       "(cmake/lvgl_font_fix.cmake)")
    endif()
endif()
