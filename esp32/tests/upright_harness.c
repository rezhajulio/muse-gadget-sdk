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
/* Display > Orientation through the real settings store (muse_settings.c) and the turn and hint maths the face uses
 * (muse_rotation.h, muse_ui.c's orient_hint).
 *
 * On the Waveshare S3 1.75C (CONFIG_MUSE_BOARD_WAVESHARE_S3_175C), held as its guide and its board file hold it, both
 * keys on the right, the top one (PWR, talk) above the bottom one (BOOT, sleep): the picture reads upright and each
 * button hint sits beside its key in Auto before any calibration, after Set upright there (and a restart), and at the
 * fixed Upright angle, lying flat too. In Auto the other three ways it's held turn the picture and the hints with it.
 * Other boards: Set upright makes the edge it's tapped at read upright, and a board never calibrated reads edge 0 as
 * upright, as before. */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "esp_log.h"
/* Retain log-tag references when compiling the settings source with host stubs. */
#undef ESP_LOGI
#undef ESP_LOGW
#define ESP_LOGI(tag, ...) ((void)(tag))
#define ESP_LOGW(tag, ...) ((void)(tag))
#include "muse_settings.c"

/* NVS: what the settings store saved, by key, kept across a restart (muse_settings_init again). */
static struct {
    char key[16];
    uint8_t v;
} s_saved[8];
static int s_nsaved;
esp_err_t nvs_flash_init(void) { return ESP_OK; }
esp_err_t nvs_flash_erase(void) { assert(!"must preserve existing settings"); return ESP_FAIL; }
esp_err_t nvs_open(const char *ns, nvs_open_mode_t mode, nvs_handle_t *h)
{
    assert(!strcmp(ns, "muse") && mode == NVS_READWRITE);
    *h = 1;
    return ESP_OK;
}
esp_err_t nvs_get_u8(nvs_handle_t h, const char *key, uint8_t *v)
{
    assert(h == 1);
    for (int i = 0; i < s_nsaved; i++) {
        if (!strcmp(s_saved[i].key, key)) {
            *v = s_saved[i].v;
            return ESP_OK;
        }
    }
    return ESP_ERR_NVS_NOT_FOUND;
}
esp_err_t nvs_get_u16(nvs_handle_t h, const char *key, uint16_t *v) { (void)h; (void)key; (void)v; return ESP_ERR_NVS_NOT_FOUND; }
esp_err_t nvs_get_str(nvs_handle_t h, const char *key, char *v, size_t *n) { (void)h; (void)key; (void)v; (void)n; return ESP_ERR_NVS_NOT_FOUND; }
esp_err_t nvs_set_u8(nvs_handle_t h, const char *key, uint8_t v)
{
    assert(h == 1 && (!strcmp(key, "upright") || !strcmp(key, "orientation")));
    int i = 0;
    while (i < s_nsaved && strcmp(s_saved[i].key, key)) i++;
    if (i == s_nsaved) {
        assert(s_nsaved < (int)(sizeof s_saved / sizeof s_saved[0]));
        snprintf(s_saved[s_nsaved++].key, sizeof s_saved[0].key, "%s", key);
    }
    s_saved[i].v = v;
    return ESP_OK;
}
esp_err_t nvs_commit(nvs_handle_t h) { assert(h == 1); return ESP_OK; }
SemaphoreHandle_t xSemaphoreCreateMutex(void) { return (void *)1; }
BaseType_t xSemaphoreTake(SemaphoreHandle_t h, TickType_t wait) { (void)wait; assert(h == (void *)1); return pdTRUE; }
BaseType_t xSemaphoreGive(SemaphoreHandle_t h) { assert(h == (void *)1); return pdTRUE; }

/* The turn the face takes (orient_screen) at edge `edge` (-1: lying flat) with the settings as they are. */
static int turn_at(int edge)
{
    return muse_target_turn(edge, muse_settings_upright(), muse_settings_orientation(), true);
}

#if CONFIG_MUSE_BOARD_WAVESHARE_S3_175C
/* The board's own hints (board_waveshare_s3_175c.c, LV_ALIGN_CENTER offsets on the glass), from the test. */
static const muse_xy_t TALK_HINT = { TALK_HINT_X, TALK_HINT_Y }, SLEEP_HINT = { SLEEP_HINT_X, SLEEP_HINT_Y };

/* The 1.75C held four ways: what its QMI8658 reads at rest, tilted back from vertical as a hand holds it (milli-g; +X
 * points at the panel's top edge and -Y at its keys, +Z out of the glass), and where the keys then are as the person
 * holding it sees them, from the screen's centre (x right, y down). The guide's way first: PWR 40 degrees above 3
 * o'clock, BOOT 40 degrees below (devices/guides/muse-waveshare-s3-175c.md, Controls). */
static const struct {
    const char *how;
    int x, y, z;
    muse_xy_t talk, sleep;
} POSES[] = {
    { "keys on the right, as its guide holds it", 930, 20, 360, { 153, -129 }, { 153, 129 } },
    { "keys along the top", -30, -920, 380, { -129, -153 }, { 129, -153 } },
    { "keys on the left", -940, -10, 330, { -153, 129 }, { -153, -129 } },
    { "keys along the bottom", 15, 910, 400, { 129, 153 }, { -129, 153 } },
};
enum { GUIDE = 0, NPOSES = sizeof POSES / sizeof POSES[0] };

static int edge_of(int pose)
{
    int edge = muse_up_edge(POSES[pose].x, POSES[pose].y, POSES[pose].z);
    assert(edge >= 0);
    return edge;
}

/* At turn q, held `pose`'s way: both hints beside their keys, the picture upright to the one holding it. */
static void expect_beside(const char *when, int pose, int q)
{
    assert(q >= 0 && q <= 3);
    muse_xy_t talk = muse_inverse_vector(TALK_HINT.x, TALK_HINT.y, (unsigned)q);
    muse_xy_t sleep = muse_inverse_vector(SLEEP_HINT.x, SLEEP_HINT.y, (unsigned)q);
    if (talk.x != POSES[pose].talk.x || talk.y != POSES[pose].talk.y || sleep.x != POSES[pose].sleep.x ||
        sleep.y != POSES[pose].sleep.y) {
        fprintf(stderr,
                "%s, held with %s: turn %d puts the talk hint at (%d,%d) and the sleep hint at (%d,%d), not beside "
                "the keys at (%d,%d) and (%d,%d)\n",
                when, POSES[pose].how, q, talk.x, talk.y, sleep.x, sleep.y, POSES[pose].talk.x, POSES[pose].talk.y,
                POSES[pose].sleep.x, POSES[pose].sleep.y);
        abort();
    }
}

static void every_pose(const char *when)
{
    for (int p = 0; p < NPOSES; p++) {
        expect_beside(when, p, turn_at(edge_of(p)));
    }
}

int main(void)
{
    assert(muse_settings_init() == ESP_OK && muse_settings_orientation() == MUSE_ROTATE_AUTO);
    every_pose("Auto, never calibrated");
    /* Set upright held as the guide holds it (muse_settings_ui.c and the console's motion.upright pass the edge). */
    muse_settings_set_upright(edge_of(GUIDE));
    every_pose("Auto after Set upright");
    assert(muse_settings_init() == ESP_OK);
    every_pose("Auto after Set upright and a restart");
    /* The fixed Upright angle: as the guide holds it, whichever edge is up or lying flat. */
    muse_settings_set_orientation(0);
    expect_beside("Upright, lying flat", GUIDE, turn_at(-1));
    for (int p = 0; p < NPOSES; p++) {
        expect_beside("Upright", GUIDE, turn_at(edge_of(p)));
    }
    assert(muse_settings_init() == ESP_OK && muse_settings_orientation() == 0);
    expect_beside("Upright after a restart", GUIDE, turn_at(-1));
    puts("PASS 1.75C upright: held as its guide holds it, the picture upright and the hints beside the keys in Auto "
         "(never calibrated, after Set upright, after a restart) and at Upright; Auto follows the other three ways");
    return 0;
}
#else
int main(void)
{
    assert(muse_settings_init() == ESP_OK && muse_settings_orientation() == MUSE_ROTATE_AUTO);
    assert(muse_settings_upright() == 0 && turn_at(0) == 0 && turn_at(2) == 2);   /* never calibrated */
    for (int edge = 3; edge >= 0; edge--) {
        muse_settings_set_upright(edge);
        assert(turn_at(edge) == 0 && turn_at((edge + 2) % 4) == 2);
        assert(muse_settings_init() == ESP_OK && turn_at(edge) == 0);
    }
    muse_settings_set_orientation(0);
    assert(turn_at(-1) == 0 && turn_at(1) == 0);
    puts("PASS upright: Set upright's edge reads upright, before and after a restart; edge 0 until then");
    return 0;
}
#endif
