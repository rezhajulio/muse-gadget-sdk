/* Copyright (c) Meta Platforms, Inc. and affiliates.
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at http://www.apache.org/licenses/LICENSE-2.0
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
#undef NDEBUG   /* its checks hold in every build type, Release included */
#include <assert.h>
#ifdef TEST_AVATAR_RING
/* The host defaults to the BLE home, which has no progress ring. */
#include "muse_home_ui.h"
#undef MUSE_HOME_UI
#define MUSE_HOME_UI 0
#endif
#include "sim_board.h"
#include "sim_platform.h"
#include "sim_services.h"
#include "muse_avatar.h"
#include "../../components/muse/muse_ui.c"

static muse_avatar_source_t selected;
static uint16_t pixels[16] = {0xf800, 0x07e0, 0x001f, 0xffff};
static muse_avatar_image_t personal = {.data={pixels,4,4},.revision=1};
static unsigned refs;
static bool motion_missing;
static unsigned motion_ticks;
void muse_avatar_motion_seen(uint32_t revision) {(void)revision;}
static muse_avatar_image_t moving={.data={pixels,4,4},.revision=0x80000001,.release=muse_avatar_release};
/* LVGL's refresh events as the motion module gets them, and the frames asked for inside one. */
static bool refreshing;
static unsigned refresh_begins,refresh_acquires;
void muse_avatar_motion_refresh(bool begin) { refresh_begins+=begin;refreshing=begin; }
/* What the frame tick tells the clip decoder about swipes, and the clip asks it makes while one holds (each one
 * asks nothing then: muse_avatar_motion_tick returns at once). */
static bool swiping;
static unsigned swiping_asks;
void muse_avatar_motion_swiping(bool active) { swiping=active; }
void muse_avatar_motion_tick(const muse_pose_t *pose) {
    (void)pose;motion_ticks++;swiping_asks+=swiping;
}
const muse_avatar_image_t *muse_avatar_motion_acquire(void) {
    refresh_acquires+=refreshing;
    if(selected!=MUSE_AVATAR_PERSONAL || motion_missing) return NULL;
    refs++;return &moving;
}
void muse_avatar_start(void) {}
muse_avatar_source_t muse_avatar_source(void) { return selected; }
void muse_avatar_select(muse_avatar_source_t source) { selected = source; }
const muse_avatar_image_t *muse_avatar_acquire(void) {
    if (selected != MUSE_AVATAR_PERSONAL) return NULL;
    refs++; return &personal;
}
void muse_avatar_release(const muse_avatar_image_t *image) { if(image) { assert((image == &personal || image == &moving) && refs); refs--; } }

#ifdef TEST_AVATAR_RING
static const uint8_t *matte;
const uint8_t *muse_avatar_image_alpha(const muse_avatar_image_t *im) {
    (void)im;
    return matte;
}

/* A matted still the canvas scales: every pixel the renderer draws from the
 * foreground stays in front of the ring, whichever filter and strip. Thin
 * strokes, here every fifth row of a 400-row source drawn into 320 rows, are
 * what a mask sampling other rows than the renderer's would lose. */
static void check_ring_mask_follows_the_renderer(void) {
    enum { SW = 40, SH = 400, SIZE = 320 };
    static uint16_t src_px[SW * SH];
    static uint8_t src_a[SW * SH];
    for (int y = 0; y < SH; y++) {
        for (int x = 0; x < SW; x++) {
            bool stroke = (y >= 102 && y <= 297 && (y - 102) % 5 == 0 && x >= 10 && x < 30) || (x == 3 && y == 200);
            src_px[y * SW + x] = stroke ? 0xf800 : 0xffff;
            src_a[y * SW + x] = stroke ? 255 : 0;
        }
    }
    const muse_avatar_pixels_t src = {src_px, SW, SH};
    for (int filter = MUSE_AVATAR_NEAREST; filter <= MUSE_AVATAR_FAST_SMOOTH; filter++) {
        for (int zoom = 900; zoom <= 1000; zoom += 50) {
            const muse_avatar_transform_t t = {.zoom_x = zoom, .zoom_y = zoom, .offset_y = 0,
                                               .filter = (muse_avatar_filter_t)filter};
            lv_draw_buf_t *strip = lv_draw_buf_create(SIZE, STRIP_ROWS, STRIP_FORMAT, LV_STRIDE_AUTO);
            assert(strip);
            unsigned drawn = 0;
            for (int y0 = 0; y0 < SIZE; y0 += STRIP_ROWS) {
                int y1 = LV_MIN(y0 + STRIP_ROWS - 1, SIZE - 1);
                lv_draw_buf_t *buf = lv_draw_buf_reshape(strip, STRIP_FORMAT, SIZE, y1 - y0 + 1, LV_STRIDE_AUTO);
                assert(buf && muse_avatar_blit_alpha_transform(&src, src_a, SIZE, &t, 0, (uint16_t *)buf->data,
                                                                buf->header.stride / sizeof(uint16_t), 0, SIZE - 1,
                                                                y0, y1));
                ring_mask(buf, &src, src_a, &t, SIZE, 0, y0);
                const uint8_t *mask = buf->data + buf->header.stride * buf->header.h;
                for (int y = 0; y <= y1 - y0; y++) {
                    const uint16_t *row = (const uint16_t *)(buf->data + y * buf->header.stride);
                    for (int x = 0; x < SIZE; x++) {
                        if (!row[x]) continue;
                        drawn++;
                        if (mask[y * (buf->header.stride / 2) + x] != LV_OPA_COVER) {
                            fprintf(stderr, "filter %d zoom %d: drawn pixel (%d,%d) masked out\n", filter, zoom, x,
                                    y0 + y);
                            assert(0);
                        }
                    }
                }
            }
            assert(drawn);
            lv_draw_buf_destroy(strip);
        }
    }
}

static void check_ring(void) {
    /* A hand in the upper-right corner covers the arc. A black detail
     * between the two coloured pixels must also remain opaque. */
    pixels[0]=0x0821; pixels[1]=0xfd00; pixels[2]=0; pixels[3]=0xfd00;
    muse_avatar_select(MUSE_AVATAR_PERSONAL);
    frame_tick(NULL);
    assert(s_ring && lv_obj_get_index(s_ring)<lv_obj_get_index(s_canvas));
    lv_arc_set_value(s_ring,RING_RANGE);
    lv_draw_buf_t *shot=lv_snapshot_take(lv_screen_active(),LV_COLOR_FORMAT_RGB565);
    assert(shot && shot->header.w==368 && shot->header.h==448);
    /* Mirrored points on the same arc, one bare and one behind the hand. */
    uint16_t *row=(uint16_t *)(shot->data+108*shot->header.stride);
    uint16_t bare=row[50],hand=row[317];
    lv_draw_buf_destroy(shot);
    lv_obj_set_hidden(s_ring,true);
    shot=lv_snapshot_take(lv_screen_active(),LV_COLOR_FORMAT_RGB565);
    assert(shot);
    row=(uint16_t *)(shot->data+108*shot->header.stride);
    assert(bare!=row[50] && hand && hand==row[317]);
    lv_obj_set_hidden(s_ring,false);
    lv_draw_buf_destroy(shot);
    lv_image_decoder_dsc_t decoder={.header=s_muse_src.header};
    assert(muse_dec_open(NULL,&decoder)==LV_RESULT_OK);
    /* A dirty tile starts and ends inside a black part of the source. */
    lv_area_t full={32,30,208,30},area={.y1=LV_COORD_MIN};
    assert(muse_dec_get_area(NULL,&decoder,&full,&area)==LV_RESULT_OK);
    const lv_draw_buf_t *buf=decoder.decoded;
    const uint8_t *mask=buf->data+buf->header.stride*buf->header.h;
    assert(!mask[0] && mask[176]==LV_OPA_COVER);
    muse_dec_close(NULL,&decoder);
    assert(!refs);
    pixels[0]=0xffff;pixels[12]=pixels[15]=0xffff;
    frame_tick(NULL);
    assert(lv_obj_get_index(s_ring)>lv_obj_get_index(s_canvas));
    static const uint8_t alpha[16]={0,255,255,255};
    matte=alpha;motion_missing=true;frame_tick(NULL);
    assert(lv_obj_get_index(s_ring)<lv_obj_get_index(s_canvas));
    muse_avatar_select(MUSE_AVATAR_BUILTIN);frame_tick(NULL);
    assert(lv_obj_get_index(s_ring)>lv_obj_get_index(s_canvas) && !refs);
}

/* A 4:3 clip as avatar_clips.py pads it to a square: black bars above and
 * below, with the codec's faint noise near the picture. A bright picture
 * leaves the ring in front where it crosses the picture beside the face. */
static void check_ring_letterbox(void) {
    enum { N=48, BAR=6 };
    static uint16_t box[N*N];
    for(int i=0;i<N*N;i++) box[i]=i/N<BAR || i/N>=N-BAR?0:0x867d;
    box[(BAR-2)*N]=box[(BAR-1)*N+20]=0x0002;
    moving.data=(muse_avatar_pixels_t){box,N,N};
    matte=NULL;motion_missing=false;
    muse_avatar_select(MUSE_AVATAR_PERSONAL);frame_tick(NULL);
    lv_draw_buf_t *shot=lv_snapshot_take(lv_screen_active(),LV_COLOR_FORMAT_RGB565);
    assert(shot);
    uint16_t *row=(uint16_t *)(shot->data+108*shot->header.stride);
    uint16_t left=row[50],right=row[317];
    lv_draw_buf_destroy(shot);
    lv_obj_set_hidden(s_ring,true);
    shot=lv_snapshot_take(lv_screen_active(),LV_COLOR_FORMAT_RGB565);
    assert(shot);
    row=(uint16_t *)(shot->data+108*shot->header.stride);
    assert(left!=row[50] && right!=row[317]);
    lv_obj_set_hidden(s_ring,false);
    lv_draw_buf_destroy(shot);
    /* The same bars around a dark backdrop keep the figure in front. */
    for(int i=0;i<N*N;i++) box[i]=i%N>=16 && i%N<32 && i/N>=20 && i/N<N-BAR?0xfd00:0;
    frame_tick(NULL);
    assert(lv_obj_get_index(s_ring)<lv_obj_get_index(s_canvas));
    muse_avatar_select(MUSE_AVATAR_BUILTIN);frame_tick(NULL);
    assert(!refs);
}
#endif

static lv_point_t finger;
static bool down;
static void read_touch(lv_indev_t *indev, lv_indev_data_t *data) {
    (void)indev; data->point=finger; data->state=down?LV_INDEV_STATE_PRESSED:LV_INDEV_STATE_RELEASED;
}
static void touch(int x,int y,bool pressed) {
    finger=(lv_point_t){x,y};down=pressed;sim_time_advance_us(20000);
    lv_indev_read(s_indev);lv_obj_update_layout(lv_screen_active());
}
/* A drag across the tiles a fifth of the way, held still, then let go: it snaps back. The clip decoder holds from
 * the drag's first frame, though the frame tick stops short of the face from the first pixel off it, until the
 * first frame with the face back and still, which asks for the clip again. */
static void check_tile_swipe(int x,int y) {
    frame_tick(NULL);
    unsigned asked=motion_ticks;
    assert(!swiping && lv_obj_get_scroll_x(s_tv)==lv_obj_get_x(s_face));
    touch(x,y,true);
    for(int i=1;i<=3;i++) {
        touch(x-i*s_w/15,y,true);frame_tick(NULL);
        assert(lv_obj_get_scroll_x(s_tv)!=lv_obj_get_x(s_face) && swiping && motion_ticks==asked);
    }
    for(int i=0;i<6;i++) {touch(x-s_w/5,y,true);frame_tick(NULL);assert(swiping && motion_ticks==asked);}
    touch(x-s_w/5,y,false);
    unsigned frames=0;
    while(lv_obj_is_scrolling(s_tv) || lv_obj_get_scroll_x(s_tv)!=lv_obj_get_x(s_face)) {
        assert(++frames<200);
        frame_tick(NULL);assert(swiping && motion_ticks==asked);
        sim_time_advance_us(16000);lv_anim_refr_now();lv_obj_update_layout(lv_screen_active());
    }
    assert(frames>1 && lv_tileview_get_tile_active(s_tv)==s_face);
    frame_tick(NULL);assert(!swiping && motion_ticks==asked+1 && !swiping_asks);
}
/* A volume drag on a compact face: the face stays put and the frame tick goes on, telling the decoder before its
 * clip ask, until the drag ends. */
static void check_volume_swipe(void) {
    muse_avatar_select(MUSE_AVATAR_PERSONAL);frame_tick(NULL);
    assert(!s_home && s_volume_hint && s_avatar_visible && !swiping);
    int x=s_w/2,y=s_h/2;
    unsigned asked=motion_ticks;
    touch(x,y,true);touch(x,y-80,true);assert(muse_ui_volume_swiping());
    frame_tick(NULL);
    assert(swiping && swiping_asks==1 && motion_ticks==asked+1 && lv_obj_get_scroll_x(s_tv)==lv_obj_get_x(s_face));
    touch(x,y-80,false);assert(!muse_ui_volume_swiping());
    frame_tick(NULL);assert(!swiping && swiping_asks==1 && motion_ticks==asked+2);
    muse_avatar_select(MUSE_AVATAR_BUILTIN);frame_tick(NULL);
}
int main(int argc,char **argv) {
    bool compact=argc>1 && !strcmp(argv[1],"compact");   /* a 240 px face, with the swipe volume */
    sim_time_reset(); sim_services_reset(); lv_init(); muse_state_init();
#ifdef TEST_AVATAR_RING
    muse_board_t board=*sim_board_get();
#if CONFIG_MUSE_BOARD_WAVESHARE_S3_175C
    board.width=board.height=466;board.round=true;board.no_ring=false;board.diagonal_in=1.75f;
#else
    board.width=368;board.height=448;board.round=false;board.no_ring=false;board.diagonal_in=1.8f;   /* whatever MUSE_SIM_BOARD */
#endif
    muse_board=&board;
    assert(!compact);
#else
    muse_board_t board=*sim_board_get();
    if(compact) board.width=board.height=240;
    muse_board=&board;
#endif
    assert(muse_ui_start()==ESP_OK);
    muse_state_set_asleep(false); muse_state_set_mode(MUSE_MODE_IDLE);
    lv_indev_set_read_cb(s_indev,read_touch);lv_obj_update_layout(lv_screen_active());
    frame_tick(NULL); assert(!s_avatar_visible && !refs);
    if(compact) {
        check_volume_swipe();
        lv_deinit();assert(!refs);
        puts("avatar UI (compact face): a volume drag holds the clip decoder passed");
        return 0;
    }
#ifdef TEST_AVATAR_RING
    check_ring_mask_follows_the_renderer();
    if (board.round) {
        /* Compare two snapshots to find a bare arc and a foreground
         * stroke at the same height. The round panel has a larger arc. */
        pixels[0]=0x0821; pixels[1]=0xfd00; pixels[2]=0; pixels[3]=0xfd00;
        muse_avatar_select(MUSE_AVATAR_PERSONAL);
        frame_tick(NULL);
        assert(s_ring && lv_obj_get_index(s_ring)<lv_obj_get_index(s_canvas));
        lv_arc_set_value(s_ring,RING_RANGE);
        lv_draw_buf_t *on=lv_snapshot_take(lv_screen_active(),LV_COLOR_FORMAT_RGB565);
        lv_obj_set_hidden(s_ring,true);
        lv_draw_buf_t *off=lv_snapshot_take(lv_screen_active(),LV_COLOR_FORMAT_RGB565);
        assert(on && off && on->header.w==466 && on->header.h==466);
        unsigned covered=0;
        for(int y=0;y<233;y++) {
            const uint16_t *a=(const uint16_t *)(on->data+y*on->header.stride);
            const uint16_t *b=(const uint16_t *)(off->data+y*off->header.stride);
            for(int x=0;x<233;x++) {
                int hand=465-x;
                if(a[x]!=b[x] && b[hand]==0xfd00 && a[hand]==b[hand]) covered++;
            }
        }
        assert(covered>0);
        lv_draw_buf_destroy(on);
        lv_draw_buf_destroy(off);
    } else {
        check_ring();
        check_ring_letterbox();
    }
    lv_deinit();
    return 0;
#endif
    muse_avatar_select(MUSE_AVATAR_PERSONAL);
    frame_tick(NULL); assert(s_avatar_visible && s_avatar_revision==0x80000001 && !refs);
    assert(s_avatar_transform.filter==MUSE_AVATAR_FAST_SMOOTH);
    motion_missing=true;frame_tick(NULL);
    assert(s_avatar_visible && s_avatar_revision==personal.revision && s_avatar_transform.filter==MUSE_AVATAR_BILINEAR);
    motion_missing=false;frame_tick(NULL);
    /* LVGL's own redraw opens every strip inside its refresh events, so the motion module keeps one frame
     * across the bands, and lets it go at the end. */
    lv_obj_invalidate(lv_screen_active());refresh_begins=refresh_acquires=0;lv_refr_now(NULL);
    assert(refresh_begins && refresh_acquires && !refreshing && !refs);

    lv_image_decoder_dsc_t decoder={.header=s_muse_src.header};
    assert(muse_dec_open(NULL,&decoder)==LV_RESULT_OK && refs==1);
    /* Source changes do not release a frame held by an open strip decoder. */
    muse_avatar_select(MUSE_AVATAR_BUILTIN);
    lv_area_t full={0,0,s_canvas_px-1,s_canvas_px-1},area={.y1=LV_COORD_MIN};
    assert(muse_dec_get_area(NULL,&decoder,&full,&area)==LV_RESULT_OK);
    muse_dec_close(NULL,&decoder);assert(!refs);
    frame_tick(NULL);assert(!s_avatar_visible);
    muse_avatar_select(MUSE_AVATAR_PERSONAL);frame_tick(NULL);
    unsigned before=motion_ticks;
    muse_ui_bench_page(true);frame_tick(NULL);
    assert(motion_ticks==before && swiping); /* Settings never requests a home frame, and holds the decoder. */
    muse_ui_bench_page(false);frame_tick(NULL);assert(motion_ticks>before && !swiping && !swiping_asks);
    int x=s_w/2,y=s_h/2;
    check_tile_swipe(x,y);
    touch(x,y,true);touch(x,y,false);assert(muse_state_happiness()>0);
    frame_tick(NULL);sim_time_advance_us(180000);frame_tick(NULL);
    assert(s_avatar_visible && s_avatar_revision==moving.revision && !refs);
    assert(s_avatar_transform.zoom_y<1000); /* the dog bounces, with no character swap */
    for(unsigned pet=0;pet<5;pet++) {
        float previous=s_avatar_reaction_start;
        touch(x,y,true);touch(x,y,false);frame_tick(NULL);
        assert(s_avatar_reaction_start>previous);
        sim_time_advance_us(180000);frame_tick(NULL);
        assert(s_avatar_visible && s_avatar_revision==moving.revision && s_avatar_transform.zoom_y<1000);
    }

    /* The v1.0 home has no volume drag (volume_swipe_harness: the compact faces). */
    touch(x,y,true);touch(x,y-80,true);assert(!muse_ui_volume_swiping());
    touch(x,y-80,false);assert(!muse_ui_volume_swiping());
    muse_state_set_mode(MUSE_MODE_LISTENING);frame_tick(NULL);assert(s_avatar_visible && s_avatar_revision==moving.revision);
    muse_state_set_mode(MUSE_MODE_SPEAKING);muse_state_set_level(1);frame_tick(NULL);assert(s_avatar_visible && s_avatar_revision==moving.revision);
    muse_state_set_asleep(true);frame_tick(NULL);
    muse_state_set_asleep(false);muse_state_set_mode(MUSE_MODE_IDLE);sim_time_advance_us(10000000);frame_tick(NULL);assert(s_avatar_visible);
    for(int i=0;i<200;i++) {
        muse_avatar_select(i%2?MUSE_AVATAR_PERSONAL:MUSE_AVATAR_BUILTIN);
        frame_tick(NULL);
        assert(s_avatar_visible==(i%2!=0) && !refs);
    }
    lv_deinit();assert(!refs);
    puts("avatar UI: default, runtime switch, pinned strip lifetime, tile swipe, touch/pet, volume, voice states, sleep/wake passed");
}
