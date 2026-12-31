/*
 * Copyright (c) Meta Platforms, Inc. and affiliates.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * The Noto Sans SC caption font, stored with LVGL's RLE compression, through
 * the real LVGL the build compiles (tests/test_cjk_noto_compressed.py):
 *
 *   decode  every glyph decoded on two threads at once comes out as it does
 *           decoded alone, as the firmware's two software draw units and the
 *           subtitle band decode glyphs at the same time;
 *   subs    muse_subs.c's own glyph path (its "glyphs" section, extracted by
 *           the test into subs_glyphs.inc) draws every glyph of the Noto
 *           fallback, and Montserrat's, with LVGL's own decoded pixels;
 *   alloc   with LVGL's allocator failing (no memory for the decoder's line
 *           buffers), no Noto glyph has a bitmap and the band draws none of
 *           them, nothing is written through NULL, and once memory is back
 *           every glyph decodes as before.
 *
 * LVGL allocates through this file (LV_STDLIB_CUSTOM), so alloc can make it fail.
 */

#include <pthread.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "lvgl.h"

LV_FONT_DECLARE(muse_font_cjk_noto_16)

/* What muse_subs.c's glyph section takes from ESP-IDF and the rest of the file. */
#define MALLOC_CAP_SPIRAM 0
#define MALLOC_CAP_8BIT 0
static void *heap_caps_aligned_alloc(size_t align, size_t size, uint32_t caps)
{
    (void)caps;
    return aligned_alloc(align, (size + align - 1) / align * align);
}
static void heap_caps_free(void *p)
{
    free(p);
}
static const lv_font_t *s_font;
static int s_bw, s_bh;

/* LVGL's allocator (LV_STDLIB_CUSTOM): the C library's, or none while s_no_memory is set. */
static atomic_int s_no_memory;
static atomic_long s_refused;

void lv_mem_init(void)
{
}

void lv_mem_deinit(void)
{
}

lv_mem_pool_t lv_mem_add_pool(void *mem, size_t bytes)
{
    (void)mem;
    (void)bytes;
    return NULL;
}

void lv_mem_remove_pool(lv_mem_pool_t pool)
{
    (void)pool;
}

void *lv_malloc_core(size_t size)
{
    if (atomic_load(&s_no_memory)) {
        atomic_fetch_add(&s_refused, 1);
        return NULL;
    }
    return malloc(size);
}

void *lv_realloc_core(void *p, size_t new_size)
{
    if (atomic_load(&s_no_memory)) {
        atomic_fetch_add(&s_refused, 1);
        return NULL;
    }
    return realloc(p, new_size);
}

void lv_free_core(void *p)
{
    free(p);
}

void lv_mem_monitor_core(lv_mem_monitor_t *mon_p)
{
    (void)mon_p;
}

lv_result_t lv_mem_test_core(void)
{
    return LV_RESULT_OK;
}

#include "subs_glyphs.inc"

static int failures;

/* Every glyph the Noto font has: its code point and its pixels decoded alone. */
typedef struct {
    uint32_t cp;
    int w, h;
    uint8_t *px;   /* w * h coverage, rows packed */
} ref_t;

static ref_t *s_refs;
static int s_nrefs;

/* A glyph's coverage through LVGL's own decode (what a label draws), rows packed into out. */
static bool lvgl_decode(const lv_font_t *font, uint32_t cp, lv_font_glyph_dsc_t *g, lv_draw_buf_t **db, uint8_t *out)
{
    memset(g, 0, sizeof(*g));
    if (!lv_font_get_glyph_dsc(font, g, cp, 0) || g->is_placeholder || !g->box_w || !g->box_h) {
        return false;
    }
    if (g->box_w > 64 || g->box_h > 64) {
        printf("FAIL: U+%04X is %dx%d, larger than the harness's 64x64\n", (unsigned)cp, g->box_w, g->box_h);
        exit(1);
    }
    lv_draw_buf_t *buf = *db ? lv_draw_buf_reshape(*db, LV_COLOR_FORMAT_A8, g->box_w, g->box_h, LV_STRIDE_AUTO) : NULL;
    if (!buf) {
        if (*db) {
            lv_draw_buf_destroy(*db);
        }
        buf = lv_draw_buf_create(64, 64, LV_COLOR_FORMAT_A8, LV_STRIDE_AUTO);
        buf = buf ? lv_draw_buf_reshape(buf, LV_COLOR_FORMAT_A8, g->box_w, g->box_h, LV_STRIDE_AUTO) : NULL;
        if (!buf) {
            printf("FAIL: no draw buffer for U+%04X\n", (unsigned)cp);
            exit(1);
        }
    }
    *db = buf;
    if (!lv_font_get_glyph_bitmap(g, buf)) {
        return false;
    }
    for (int r = 0; r < g->box_h; r++) {
        memcpy(out + r * g->box_w, buf->data + r * buf->header.stride, (size_t)g->box_w);
    }
    return true;
}

static void collect(void)
{
    static const uint32_t ranges[][2] = { { 0x3000, 0x30FF }, { 0x4E00, 0x9FFF }, { 0xFF00, 0xFFEF } };
    s_refs = calloc(8192, sizeof(*s_refs));
    lv_draw_buf_t *db = NULL;
    uint8_t px[64 * 64];
    for (size_t i = 0; i < sizeof(ranges) / sizeof(ranges[0]); i++) {
        for (uint32_t cp = ranges[i][0]; cp <= ranges[i][1]; cp++) {
            lv_font_glyph_dsc_t g;
            if (!lvgl_decode(&muse_font_cjk_noto_16, cp, &g, &db, px)) {
                continue;
            }
            ref_t *r = &s_refs[s_nrefs++];
            r->cp = cp;
            r->w = g.box_w;
            r->h = g.box_h;
            r->px = malloc((size_t)g.box_w * g.box_h);
            memcpy(r->px, px, (size_t)g.box_w * g.box_h);
        }
    }
    if (db) {
        lv_draw_buf_destroy(db);
    }
    printf("glyphs: %d with pixels\n", s_nrefs);
}

/* ---- decode: two threads at once ---------------------------------------- */

#define PASSES 4

/* The threads' start line (macOS has no pthread_barrier_t). */
static pthread_mutex_t s_start_mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t s_start_cv = PTHREAD_COND_INITIALIZER;
static int s_waiting;

static void start_line(void)
{
    pthread_mutex_lock(&s_start_mu);
    if (++s_waiting == 2) {
        pthread_cond_broadcast(&s_start_cv);
    }
    while (s_waiting < 2) {
        pthread_cond_wait(&s_start_cv, &s_start_mu);
    }
    pthread_mutex_unlock(&s_start_mu);
}

static void *decode_all(void *arg)
{
    long *wrong = arg;
    lv_draw_buf_t *db = NULL;
    uint8_t px[64 * 64];
    start_line();
    for (int pass = 0; pass < PASSES; pass++) {
        for (int i = 0; i < s_nrefs; i++) {
            const ref_t *r = &s_refs[i];
            lv_font_glyph_dsc_t g;
            if (!lvgl_decode(&muse_font_cjk_noto_16, r->cp, &g, &db, px) || g.box_w != r->w || g.box_h != r->h ||
                memcmp(px, r->px, (size_t)r->w * r->h) != 0) {
                (*wrong)++;
            }
        }
    }
    if (db) {
        lv_draw_buf_destroy(db);
    }
    return NULL;
}

static void test_decode(void)
{
    pthread_t t[2];
    long wrong[2] = { 0, 0 };
    for (int i = 0; i < 2; i++) {
        pthread_create(&t[i], NULL, decode_all, &wrong[i]);
    }
    for (int i = 0; i < 2; i++) {
        pthread_join(t[i], NULL);
    }
    long n = (long)s_nrefs * PASSES;
    printf("decode: two threads at once, %ld glyphs each: %ld and %ld differ from the glyph decoded alone\n", n,
           wrong[0], wrong[1]);
    if (wrong[0] || wrong[1]) {
        failures++;
    }
}

/* ---- subs: muse_subs.c's draw_line --------------------------------------- */

/* draw_line's band: room for the widest glyph and its offsets. */
#define BAND_W 96
#define BAND_H 48
#define X0 16
#define Y0 4

static int utf8(uint32_t cp, char *s)
{
    if (cp < 0x80) {
        s[0] = (char)cp;
        s[1] = 0;
        return 1;
    }
    if (cp < 0x800) {
        s[0] = (char)(0xC0 | cp >> 6);
        s[1] = (char)(0x80 | (cp & 0x3F));
        s[2] = 0;
        return 2;
    }
    s[0] = (char)(0xE0 | cp >> 12);
    s[1] = (char)(0x80 | (cp >> 6 & 0x3F));
    s[2] = (char)(0x80 | (cp & 0x3F));
    s[3] = 0;
    return 3;
}

/* One glyph drawn by draw_line, against LVGL's decode of it at the place draw_line puts it. */
static bool subs_glyph_ok(uint32_t cp, lv_draw_buf_t **db, int *n_drawn)
{
    static uint8_t band[BAND_W * BAND_H], want[BAND_W * BAND_H];
    uint8_t px[64 * 64];
    lv_font_glyph_dsc_t g;
    memset(want, 0, sizeof(want));
    if (lvgl_decode(s_font, cp, &g, db, px)) {
        int gx = X0 + g.ofs_x;
        int gy = Y0 + (s_font->line_height - s_font->base_line) - g.box_h - g.ofs_y;
        for (int r = 0; r < g.box_h; r++) {
            for (int c = 0; c < g.box_w; c++) {
                int x = gx + c, y = gy + r;
                if (x >= 0 && x < BAND_W && y >= 0 && y < BAND_H) {
                    want[y * BAND_W + x] = px[r * g.box_w + c];
                }
            }
        }
        (*n_drawn)++;
    }
    char s[5];
    utf8(cp, s);
    memset(band, 0, sizeof(band));
    draw_line(band, X0, Y0, s);
    if (memcmp(band, want, sizeof(band)) != 0) {
        int diff = 0;
        for (int i = 0; i < BAND_W * BAND_H; i++) {
            diff += band[i] != want[i];
        }
        if (failures < 8) {
            printf("FAIL subs: U+%04X: %d of the band's pixels differ from LVGL's decode\n", (unsigned)cp, diff);
        }
        return false;
    }
    return true;
}

/* geometry()'s font on a >= 360 px panel: Montserrat 28 falling back to the captions' CJK font. */
static void subs_band(void)
{
    static lv_font_t cjk;
    cjk = lv_font_montserrat_28;
    cjk.fallback = &muse_font_cjk_noto_16;
    s_font = &cjk;
    s_bw = BAND_W;
    s_bh = BAND_H;
}

static void test_subs(void)
{
    subs_band();
    lv_draw_buf_t *db = NULL;
    int wrong_cjk = 0, wrong_latin = 0, drawn_cjk = 0, drawn_latin = 0;
    for (int i = 0; i < s_nrefs; i++) {
        lv_font_glyph_dsc_t g;
        /* The fallback's glyphs: what Montserrat lacks. */
        if (lv_font_get_glyph_dsc(&lv_font_montserrat_28, &g, s_refs[i].cp, 0)) {
            continue;
        }
        if (!subs_glyph_ok(s_refs[i].cp, &db, &drawn_cjk)) {
            wrong_cjk++;
        }
    }
    for (uint32_t cp = 0x21; cp < 0x7F; cp++) {
        if (!subs_glyph_ok(cp, &db, &drawn_latin)) {
            wrong_latin++;
        }
    }
    if (db) {
        lv_draw_buf_destroy(db);
    }
    printf("subs: %d Noto glyphs drawn, %d differ from LVGL's decode; %d Montserrat glyphs drawn, %d differ\n",
           drawn_cjk, wrong_cjk, drawn_latin, wrong_latin);
    if (wrong_cjk || wrong_latin || drawn_cjk < 7000 || drawn_latin != 94) {
        failures++;
    }
}

/* ---- alloc: no memory for the decoder ------------------------------------ */

static void test_alloc(void)
{
    subs_band();
    uint8_t px[64 * 64];
    lv_draw_buf_t *db = lv_draw_buf_create(64, 64, LV_COLOR_FORMAT_A8, LV_STRIDE_AUTO);
    /* The band's line "A" + U+4E00 as it should come out with no memory: the A alone. */
    static uint8_t band[BAND_W * BAND_H], want[BAND_W * BAND_H];
    memset(want, 0, sizeof(want));
    lv_font_glyph_dsc_t g;
    if (!db || !lvgl_decode(s_font, 'A', &g, &db, px)) {
        printf("FAIL alloc: no A\n");
        exit(1);
    }
    int gx = X0 + g.ofs_x, gy = Y0 + (s_font->line_height - s_font->base_line) - g.box_h - g.ofs_y;
    for (int r = 0; r < g.box_h; r++) {
        memcpy(&want[(gy + r) * BAND_W + gx], &px[r * g.box_w], (size_t)g.box_w);
    }

    atomic_store(&s_no_memory, 1);
    int without = 0;
    for (int i = 0; i < s_nrefs; i++) {
        lv_font_glyph_dsc_t n;
        memset(&n, 0, sizeof(n));
        if (lv_font_get_glyph_dsc(&muse_font_cjk_noto_16, &n, s_refs[i].cp, 0) && !lv_font_get_glyph_bitmap(&n, db)) {
            without++;
        }
    }
    lv_font_glyph_dsc_t a;
    memset(&a, 0, sizeof(a));
    bool latin = lv_font_get_glyph_dsc(&lv_font_montserrat_28, &a, 'A', 0) && lv_font_get_glyph_bitmap(&a, db);
    memset(band, 0, sizeof(band));
    draw_line(band, X0, Y0, "A\xE4\xB8\x80");
    bool band_ok = memcmp(band, want, sizeof(band)) == 0;
    atomic_store(&s_no_memory, 0);
    long refused = atomic_load(&s_refused);

    int again = 0;
    for (int i = 0; i < s_nrefs; i++) {
        const ref_t *r = &s_refs[i];
        lv_font_glyph_dsc_t n;
        if (lvgl_decode(&muse_font_cjk_noto_16, r->cp, &n, &db, px) && n.box_w == r->w && n.box_h == r->h &&
            memcmp(px, r->px, (size_t)r->w * r->h) == 0) {
            again++;
        }
    }
    lv_draw_buf_destroy(db);
    printf("alloc: with no memory, %d of %d Noto glyphs had no bitmap (%ld allocations refused), "
           "Montserrat's A %s, the band drew %s; with memory, %d decoded as before\n",
           without, s_nrefs, refused, latin ? "drew" : "didn't draw", band_ok ? "the A alone" : "something else",
           again);
    if (without != s_nrefs || refused < s_nrefs || !latin || !band_ok || again != s_nrefs) {
        failures++;
    }
}

int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IOLBF, 0);   /* each result as it comes: a crash keeps the ones before it */
    lv_init();
    collect();
    if (s_nrefs < 7000) {
        printf("FAIL: only %d Noto glyphs\n", s_nrefs);
        return 1;
    }
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "decode")) {
            test_decode();
        } else if (!strcmp(argv[i], "subs")) {
            test_subs();
        } else if (!strcmp(argv[i], "alloc")) {
            test_alloc();
        }
    }
    for (int i = 0; i < s_nrefs; i++) {
        free(s_refs[i].px);
    }
    free(s_refs);
    lv_deinit();
    if (failures) {
        printf("%d failed\n", failures);
        return 1;
    }
    printf("all passed\n");
    return 0;
}
