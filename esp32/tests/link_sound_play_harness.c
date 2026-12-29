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

// Drives sound_play.c against a fake daemon on a fake session, a fake clock,
// decoder and voice task. The file streams in segments (Range requests no
// larger than a frame the fake session takes, each on the session that
// asked), decoded and queued a segment at a time by one decoder that gets
// every byte once, in order, what it held back first; the answer goes after
// the first segment queues, so a failure after that just stops the stream. A
// file of exactly 16 MB passes (cut at 600 s) and a sized one byte more
// doesn't; a session or owner change drops the work; one worker task, never
// deleted, does every stream; and every request gets one result, its
// buffers all freed.

#include <setjmp.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cJSON.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "muse_chat.h"
#include "muse_avatar_motion.h"
#include "muse_settings.h"
#include "muse_voice.h"
#include "noise_control.h"
#include "sound_play.h"

#define MAX_BODY (16 * 1024)        // the largest body the session takes in one frame
// A frame's body past its head: noise_ctrl_req_max_body() leaves 2 KB of the frame for both. The daemon sends a body
// in one frame, and one larger than the session's buffer ends the whole session (noise_control.h).
#define FRAME_BODY_MAX (MAX_BODY + 2048)
#define SOUND_CAP (16 * 1024 * 1024)
#define MAX_FRAMES (16000 * 600)
#define SEG_CAP_FRAMES (16000 * 6)   // one segment's decode cap
#define GEN 0x1234567890ULL
#define SESSION 77u

static void fail_at(const char *file, int line, const char *fmt, ...) {
    va_list ap;
    fprintf(stderr, "%s:%d: ", file, line);
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    fputc('\n', stderr);
    exit(1);
}

#define CHECK(cond, ...) \
    do { \
        if (!(cond)) fail_at(__FILE__, __LINE__, __VA_ARGS__); \
    } while (0)

// ---- Allocations -------------------------------------------------------------

// Every buffer sound_play.c and the fake decoder allocate, so a leak or a
// double free fails the harness even without LeakSanitizer.
static struct {
    void *ptr;
    size_t size;
    bool spiram;
} g_allocs[16];
static unsigned g_alloc_calls, g_fail_alloc;
static bool g_fail_big;   // the segment buffer can't be had

static void *track(size_t size, bool spiram) {
    if (++g_alloc_calls == g_fail_alloc) return NULL;
    void *ptr = malloc(size ? size : 1);
    CHECK(ptr, "malloc");
    for (size_t i = 0; i < sizeof(g_allocs) / sizeof(g_allocs[0]); i++) {
        if (g_allocs[i].ptr) continue;
        g_allocs[i].ptr = ptr;
        g_allocs[i].size = size;
        g_allocs[i].spiram = spiram;
        return ptr;
    }
    CHECK(false, "too many live allocations");
    return NULL;
}

static int live_allocs(void) {
    int n = 0;
    for (size_t i = 0; i < sizeof(g_allocs) / sizeof(g_allocs[0]); i++) n += g_allocs[i].ptr != NULL;
    return n;
}

void *sound_test_malloc(size_t size) {
    return track(size, false);
}

void *sound_test_calloc(size_t count, size_t size) {
    void *ptr = track(count * size, false);
    if (ptr) memset(ptr, 0, count * size);
    return ptr;
}

void sound_test_free(void *ptr) {
    if (!ptr) return;
    for (size_t i = 0; i < sizeof(g_allocs) / sizeof(g_allocs[0]); i++) {
        if (g_allocs[i].ptr != ptr) continue;
        g_allocs[i].ptr = NULL;
        free(ptr);
        return;
    }
    CHECK(false, "free of a buffer that isn't live");
}

/* PSRAM and an avatar clip holding some of it, as muse_avatar_motion.c accounts
 * them: a yield releases the worker's share, its frame only when dropped. */
static size_t g_psram_free, g_avatar_held, g_avatar_frame;
static int g_avatar_yields, g_avatar_drops;
size_t heap_caps_get_free_size(int caps) { (void)caps; return g_psram_free; }
bool muse_avatar_motion_frees(size_t need) {
    return g_psram_free < need && g_psram_free + g_avatar_held + g_avatar_frame >= need;
}
bool muse_avatar_motion_yield(bool yield) {
    if (yield) { ++g_avatar_yields; g_psram_free += g_avatar_held; g_avatar_held = 0; }
    else { CHECK(g_avatar_yields > 0, "a yield released twice"); --g_avatar_yields; }
    return true;
}
bool muse_avatar_motion_drop_frame(void) {
    if (!g_avatar_yields || !g_avatar_frame) return false;
    ++g_avatar_drops; g_psram_free += g_avatar_frame; g_avatar_frame = 0; return true;
}

void *heap_caps_malloc(size_t size, int caps) {
    CHECK(caps & MALLOC_CAP_SPIRAM, "the %zu-byte download buffer belongs in PSRAM", size);
    if (g_fail_big && size >= SOUND_CAP) return NULL;
    return track(size, true);
}

void *heap_caps_realloc(void *ptr, size_t size, int caps) {
    CHECK(caps & MALLOC_CAP_SPIRAM, "the %zu-byte download buffer belongs in PSRAM", size);
    if (g_fail_big) return NULL;
    if (!ptr) return track(size, true);   // a malloc, failing as one would
    for (size_t i = 0; i < sizeof(g_allocs) / sizeof(g_allocs[0]); i++) {
        if (g_allocs[i].ptr != ptr) continue;
        void *moved = realloc(ptr, size ? size : 1);
        CHECK(moved, "realloc");
        g_allocs[i].ptr = moved;
        g_allocs[i].size = size;
        return moved;
    }
    CHECK(false, "realloc of a buffer that isn't live");
    return NULL;
}

static size_t alloc_size(const void *ptr) {
    for (size_t i = 0; i < sizeof(g_allocs) / sizeof(g_allocs[0]); i++) {
        if (g_allocs[i].ptr == ptr) return g_allocs[i].size;
    }
    return 0;
}

// ---- Clock and tasks ---------------------------------------------------------

static int64_t g_now_us;

int64_t esp_timer_get_time(void) {
    return g_now_us;
}

static void vm_tick(void);

static int64_t g_change_session_at_us;   // the session changes once the clock passes this (0: never)
static uint32_t g_live;                  // noise_ctrl_session_live()
static int64_t g_clip_held_until_us;     // a queued segment waits (behind a call, say) until the clock passes this
static int64_t g_press_at_us;            // a talk press once the clock passes this (0: never): a stop for good
static void press_now(void);

// Each wait of the download task is a turn of the session task, which may
// deliver the next frame.
void vTaskDelay(int ticks) {
    g_now_us += (int64_t)ticks * 1000;
    if (g_change_session_at_us && g_now_us >= g_change_session_at_us) {
        g_change_session_at_us = 0;
        g_live++;
    }
    if (g_press_at_us && g_now_us >= g_press_at_us) {
        g_press_at_us = 0;
        press_now();
    }
    vm_tick();
}

// The worker: created once, then woken for each job. A wake runs it until it
// waits again, which comes back here.
#define WORKER ((TaskHandle_t)0x5050)
static bool g_fail_task, g_hold_task, g_job_waiting, g_in_worker;
static TaskFunction_t g_worker;
static void *g_worker_arg;
static unsigned g_worker_stack, g_worker_caps, g_workers, g_jobs;
static int g_notes;
static jmp_buf g_worker_waits;

BaseType_t xTaskCreateWithCaps(TaskFunction_t task, const char *name, unsigned stack_depth, void *params,
                               unsigned priority, TaskHandle_t *out_handle, unsigned caps) {
    (void)name;
    (void)priority;
    if (g_fail_task) return pdFALSE;
    g_workers++;
    g_worker = task;
    g_worker_arg = params;
    g_worker_stack = stack_depth;
    g_worker_caps = caps;
    *out_handle = WORKER;
    return pdPASS;
}

void vTaskDeleteWithCaps(TaskHandle_t task) {
    (void)task;
    CHECK(false, "the worker is never deleted");
}

static void run_worker(void) {
    if (!setjmp(g_worker_waits)) {
        g_in_worker = true;
        g_worker(g_worker_arg);
        CHECK(false, "the worker returned");
    }
    g_in_worker = false;
}

unsigned ulTaskNotifyTake(BaseType_t clear_on_exit, TickType_t ticks) {
    CHECK(g_in_worker && clear_on_exit && ticks == portMAX_DELAY, "only the worker waits, for its next job");
    if (g_notes) {
        g_notes = 0;
        return 1;
    }
    longjmp(g_worker_waits, 1);
}

void xTaskNotifyGive(TaskHandle_t task) {
    CHECK(task == WORKER && g_worker, "a job goes to the worker");
    g_jobs++;
    g_notes++;
    if (g_hold_task) {   // given, not yet run: the next command finds it busy
        g_job_waiting = true;
        return;
    }
    run_worker();
}

SemaphoreHandle_t xSemaphoreCreateMutex(void) {
    return (SemaphoreHandle_t)1;
}

BaseType_t xSemaphoreTake(SemaphoreHandle_t semaphore, TickType_t wait_ticks) {
    (void)semaphore;
    (void)wait_ticks;
    return pdTRUE;
}

BaseType_t xSemaphoreGive(SemaphoreHandle_t semaphore) {
    (void)semaphore;
    return pdTRUE;
}

// ---- Fake daemon and session -------------------------------------------------

// The file on the VM, whose byte at offset i is (uint8_t)i, served one frame
// per turn of the session task, as much of the reply as it likes in each.
static size_t g_file_len, g_frame_bytes;
static int g_error_status;        // 0, or every reply's status
static bool g_ignore_range;       // answer Range with the whole file
static size_t g_drop_at;          // the stream ends (-1) once this many bytes went
static bool g_drop_changes_session;   // ...because the session ended
static int g_stall_after;         // frames sent before the daemon goes quiet
static int g_change_after_request;    // the session changes once this request ends (0: never)
static bool g_refuse_open;        // the session can't take a request
static bool g_no_content_range;   // a 206 or 416 without Content-Range
static int g_cr_from, g_cr_until; // Content-Range only on requests from, until (1-based; 0: no bound)
static bool g_cr_star;            // Content-Range "bytes */g_cr_star_total", the form a 416 takes
static size_t g_cr_star_total;
static bool g_wrong_start;        // Content-Range names a range one byte on from the one asked for
static int g_short_body;          // that request's (1-based; 0: none) 206 body is half the range it names
static int g_resize_at_request;   // before this request (1-based; 0: never) the file becomes g_resize_to,
static size_t g_resize_to;        // ...with the ETag g_resize_etag
static char g_etag[32];           // the file's strong ETag ("": none)
static char g_resize_etag[32];

#define MAX_REQUESTS 1200
static char g_ranges[MAX_REQUESTS][48];
static uint32_t g_req_session[MAX_REQUESTS];
static char g_path[300];
static int g_requests, g_cancels, g_frames_sent;
static size_t g_bytes_sent;
static noise_ctrl_req_cb g_cb;
static noise_ctrl_req_hdr_cb g_hdr_cb;
static char g_content_range[64];
static void *g_ctx;
static int64_t g_id;
// A scripted reply for one request (by request number), overriding the fake daemon's.
static struct scripted_reply {
    bool on;
    int status;
    size_t pos, end;
    const char *cr, *etag, *clen;   // etag "": none sent; NULL: the daemon's own
} g_script[MAX_REQUESTS];
static const char *g_reply_etag, *g_clen;
static bool g_answering, g_head_sent;
static int g_status;
static size_t g_pos, g_end;

uint32_t noise_ctrl_session_live(void) {
    return g_live;
}

size_t noise_ctrl_req_max_body(void) {
    return MAX_BODY;
}

int64_t noise_ctrl_req_open_bound_hdr(uint32_t session, bool gadget_api, const char *verb, const char *path,
                                      const char *const *headers, bool end_body, noise_ctrl_req_cb cb,
                                      noise_ctrl_req_hdr_cb hdr_cb, void *ctx) {
    CHECK(!gadget_api && !strcmp(verb, "GET") && end_body && hdr_cb, "expected a bodiless GET to the daemon");
    if (session != g_live || !g_live || g_refuse_open) return 0;   // bound: only on the session open now
    CHECK(g_requests < MAX_REQUESTS, "too many requests");
    const char *range = NULL, *if_range = NULL;
    for (const char *const *h = headers; h && *h; h += 2) {
        if (!strcmp(h[0], "If-Range")) {
            if_range = h[1];
            continue;
        }
        CHECK(!strcmp(h[0], "Range"), "unexpected header %s", h[0]);
        range = h[1];
    }
    CHECK(range, "every GET names its range");
    if (g_resize_at_request && g_requests + 1 == g_resize_at_request) {
        g_file_len = g_resize_to;
        snprintf(g_etag, sizeof(g_etag), "%s", g_resize_etag);
    }
    g_req_session[g_requests] = session;
    snprintf(g_ranges[g_requests++], sizeof(g_ranges[0]), "%s", range);
    snprintf(g_path, sizeof(g_path), "%s", path);
    g_cb = cb;
    g_hdr_cb = hdr_cb;
    g_ctx = ctx;
    g_answering = true;
    g_head_sent = false;
    unsigned from = 0, to = 0;
    CHECK(sscanf(range, "bytes=%u-%u", &from, &to) == 2 && to >= from, "bad range %s", range);
    CHECK(to - from + 1 <= MAX_BODY, "range %s could come back in a frame the session can't take", range);
    if (g_error_status) {
        g_status = g_error_status;
        g_pos = g_end = 0;
    } else if (g_ignore_range || (if_range && strcmp(if_range, g_etag))) {
        g_status = 200;   // ignoring Range, or If-Range names another file: the whole one there now
        g_pos = 0;
        g_end = g_file_len;
    } else {
        g_status = from < g_file_len ? 206 : 416;
        g_pos = from < g_file_len ? from : 0;
        g_end = from < g_file_len ? (to + 1 < g_file_len ? to + 1 : g_file_len) : 0;
    }
    g_content_range[0] = '\0';
    if (g_status == 206) {
        snprintf(g_content_range, sizeof(g_content_range), "bytes %zu-%zu/%zu", g_pos + g_wrong_start, g_end - 1,
                 g_file_len);
        if (g_short_body == g_requests) g_end = g_pos + (g_end - g_pos) / 2;
    } else if (g_status == 416) {
        snprintf(g_content_range, sizeof(g_content_range), "bytes */%zu", g_file_len);
    }
    if (g_cr_star && g_content_range[0]) {
        snprintf(g_content_range, sizeof(g_content_range), "bytes */%zu", g_cr_star_total);
    }
    if ((g_cr_from && g_requests < g_cr_from) || (g_cr_until && g_requests > g_cr_until)) g_content_range[0] = '\0';
    g_reply_etag = g_clen = NULL;
    if (g_script[g_requests - 1].on) {
        struct scripted_reply *s = &g_script[g_requests - 1];
        g_status = s->status;
        g_pos = s->pos;
        g_end = s->end;
        snprintf(g_content_range, sizeof(g_content_range), "%s", s->cr ? s->cr : "");
        g_reply_etag = s->etag;
        g_clen = s->clen;
    }
    return ++g_id;
}

void noise_ctrl_req_cancel(int64_t id) {
    CHECK(id == g_id, "cancelled stream %lld, not the open one", (long long)id);
    g_cancels++;
    g_answering = false;
}

static void vm_tick(void) {
    if (!g_answering || g_frames_sent >= g_stall_after) return;
    size_t n = g_end - g_pos;
    if (n > g_frame_bytes) n = g_frame_bytes;
    if (g_drop_at && g_bytes_sent + n > g_drop_at) {
        g_answering = false;
        if (g_drop_changes_session) g_live++;
        g_cb(g_ctx, -1, NULL, 0, true);
        return;
    }
    if (n > FRAME_BODY_MAX) {   // the session can't take the frame: it ends, every request with it
        g_answering = false;
        g_live++;
        g_cb(g_ctx, NOISE_CTRL_REQ_TOO_LARGE, NULL, 0, true);
        return;
    }
    uint8_t *data = n ? malloc(n) : NULL;
    for (size_t i = 0; i < n; i++) data[i] = (uint8_t)(g_pos + i);
    int status = g_head_sent ? 0 : g_status;
    if (!g_head_sent && g_content_range[0] && !g_no_content_range) {
        g_hdr_cb(g_ctx, "Content-Range", strlen("Content-Range"), g_content_range, strlen(g_content_range));
    }
    if (!g_head_sent && g_clen) {
        g_hdr_cb(g_ctx, "Content-Length", strlen("Content-Length"), g_clen, strlen(g_clen));
    }
    if (!g_head_sent && g_reply_etag) {
        if (g_reply_etag[0]) g_hdr_cb(g_ctx, "ETag", strlen("ETag"), g_reply_etag, strlen(g_reply_etag));
    } else if (!g_head_sent && g_etag[0] && g_status != 404) {
        g_hdr_cb(g_ctx, "ETag", strlen("ETag"), g_etag, strlen(g_etag));
    }
    g_head_sent = true;
    g_pos += n;
    g_bytes_sent += n;
    g_frames_sent++;
    bool end = g_pos == g_end;
    if (end) g_answering = false;
    if (end && g_change_after_request == g_requests) g_live++;
    g_cb(g_ctx, status, data, n, end);
    free(data);
}

// ---- Results -----------------------------------------------------------------

static cJSON *g_result;
static noise_ctrl_session_generation_t g_result_gen;
static char g_result_id[64];
static int g_results;
static bool g_null_result_ok;   // a result's JSON couldn't be allocated
static void (*g_on_result)(const char *request_id, cJSON *result);   // takes every result instead, and frees it
static bool g_probe_busy;       // as the answer goes, ask again: busy, or free (its job can't be allocated)
static int g_busy_at_answer = -1;

void noise_ctrl_send_command_result(noise_ctrl_session_generation_t session_generation, const char *request_id,
                                    cJSON *result) {
    CHECK(result || g_null_result_ok, "a NULL result is dropped, and Muse waits out timeout_ms");
    if (g_on_result) {
        g_results++;
        g_on_result(request_id, result);
        return;
    }
    CHECK(!g_result, "a second result for one request");
    g_results++;
    if (g_probe_busy) {
        g_fail_alloc = g_alloc_calls + 1;
        cJSON *params = cJSON_CreateObject();
        cJSON_AddStringToObject(params, "path", "again.mp3");
        cJSON *again = sound_play_command(params, "req-43", GEN);
        cJSON_Delete(params);
        const char *message =
            cJSON_GetStringValue(cJSON_GetObjectItem(cJSON_GetObjectItem(again, "error"), "message"));
        CHECK(message, "asked again: %s", cJSON_PrintUnformatted(again));
        g_busy_at_answer = strstr(message, "still downloading") != NULL;
        cJSON_Delete(again);
    }
    g_result = result;
    g_result_gen = session_generation;
    snprintf(g_result_id, sizeof(g_result_id), "%s", request_id ? request_id : "(null)");
}

// ---- Fake decoder and voice task ---------------------------------------------

// The file as the decoder sees it: an ID3v2 tag of g_id3 bytes, then frames of g_mp3_frame bytes, each
// g_mp3_samples samples (1 and 1 by default: a sample a byte). As the real one (muse_chat_mp3_stream_decode), it
// takes a frame only whole, holds the last g_mp3_hold bytes back unless the file ends there, stops before a frame
// past max_frames, and skips the tag by its size, saying how much of it is still to come. Not an MP3: nothing
// decodes, and past 32 KB of it, nothing more will.
#define JUNK_MAX (32 * 1024)
static bool g_not_mp3, g_decode_oom, g_stream_oom;
static void (*g_during_decode)(void);
static int g_decodes;
static size_t g_decode_buf_size, g_mp3_frame, g_mp3_samples, g_mp3_hold, g_id3;
static size_t g_stream_pos;   // the file offset of the first byte the decoder hasn't used: each call starts there
static size_t g_decode_lens[MAX_REQUESTS];
static int64_t g_decode_deadline;
static muse_chat_mp3_stream_t *g_stream;

muse_chat_mp3_stream_t *muse_chat_mp3_stream_new(void) {
    CHECK(!g_stream, "one decoder at a time");
    if (g_stream_oom) return NULL;
    g_stream = sound_test_malloc(16 * 1024);
    g_stream_pos = 0;
    return g_stream;
}

void muse_chat_mp3_stream_free(muse_chat_mp3_stream_t *stream) {
    CHECK(stream == g_stream, "freed another decoder");
    sound_test_free(stream);
    g_stream = NULL;
}

void muse_chat_mp3_stream_skipped(muse_chat_mp3_stream_t *stream, size_t n) {
    CHECK(stream == g_stream && g_stream_pos + n <= g_id3, "skipped %zu bytes that aren't the tag's", n);
    g_stream_pos += n;
}

size_t muse_chat_mp3_stream_decode(muse_chat_mp3_stream_t *stream, const uint8_t *mp3, size_t len, bool end,
                                   size_t max_frames, int16_t **pcm, muse_chat_mp3_progress_t *p,
                                   int64_t deadline_us) {
    CHECK(stream && stream == g_stream, "decoded on another decoder");
    CHECK(max_frames == SEG_CAP_FRAMES, "decoded to %zu samples, not a segment", max_frames);
    // Every byte reaches the decoder once, in order: each call starts where the last one's use ended.
    for (size_t i = 0; i < len; i++)
        CHECK(mp3[i] == (uint8_t)(g_stream_pos + i), "byte %zu decoded as %u", g_stream_pos + i, mp3[i]);
    CHECK(g_decodes < MAX_REQUESTS, "too many decodes");
    g_decode_lens[g_decodes++] = len;
    g_decode_deadline = deadline_us;
    if (alloc_size(mp3) > g_decode_buf_size) g_decode_buf_size = alloc_size(mp3);
    if (g_during_decode) g_during_decode();
    memset(p, 0, sizeof(*p));
    *pcm = NULL;
    if (g_decode_oom) return 0;   // its buffers or its task: nothing allocated
    size_t at = 0, frames = 0;
    if (g_stream_pos < g_id3) {   // the tag
        size_t tag = g_id3 - g_stream_pos;
        at = tag < len ? tag : len;
        p->skip = end || tag <= len ? 0 : tag - len;
    }
    if (g_not_mp3) {   // searched, but for the bytes held back
        if (end) at = len;
        else if (len - at > g_mp3_hold) at = len - g_mp3_hold;
        p->junk = g_stream_pos + at > g_id3 + JUNK_MAX;
        if (p->junk) at = len;
    } else {
        while (len - at >= g_mp3_frame && (end || len - at > g_mp3_hold) && frames + g_mp3_samples <= max_frames) {
            at += g_mp3_frame;
            frames += g_mp3_samples;
            p->audio += g_mp3_frame;
        }
        if (end && len - at < g_mp3_frame) at = len;   // a frame the file cuts short: no samples
    }
    p->used = at;
    g_stream_pos += at;
    *pcm = sound_test_malloc((frames ? frames : 1) * sizeof(int16_t));
    return frames;
}

// What the fake decoder makes of a file of len bytes: whole frames after the tag, at most 600 s.
static size_t file_frames(size_t len) {
    size_t frames = len > g_id3 ? (len - g_id3) / g_mp3_frame * g_mp3_samples : 0;
    return frames < MAX_FRAMES ? frames : MAX_FRAMES;
}

static bool g_supported = true, g_speaker_on = true;
static int g_volume = 50;
static unsigned g_owner = 5;
static uint32_t g_drops;   // muse_voice_clip_drops(): each talk press, call starting or mute stops a sound for good
static int16_t *g_clip;
static size_t g_clip_frames;
static int g_clip_requests;
static muse_voice_clip_fence_t g_clip_fence;
static uint32_t g_clip_token;
static bool g_json_fails_after_busy;   // the next cJSON allocation after a busy refusal fails
static bool g_json_fail_next;
static int g_json_fail_in;   // fail the nth cJSON allocation from now

static void *json_malloc(size_t n) {
    if (g_json_fail_in && --g_json_fail_in == 0) return NULL;
    if (g_json_fail_next) {
        g_json_fail_next = false;
        return NULL;
    }
    return malloc(n);
}

static bool g_quiet;          // muse_motion_quiet(): face down
static bool g_clip_external;  // filled by a test, not the stream: never auto-finishes
static size_t g_queued_frames;   // every segment queued, finished or not
static int g_pending_checks;
static bool g_clip_playing;   // the voice task plays a clip

bool muse_voice_clip_supported(void) {
    return g_supported;
}

bool muse_voice_clip_muted(void) {
    return !g_speaker_on || g_volume <= 0 || g_quiet;
}

static void (*g_after_pending_check)(void);   // runs once, just after a look at the clip slot

bool muse_voice_clip_pending(void) {
    // A streamed segment finishes playing after a couple of looks, so the
    // next segment can queue (once whatever holds it is over); an external
    // clip waits for its test.
    if (g_clip && !g_clip_external && g_now_us >= g_clip_held_until_us && ++g_pending_checks >= 2) {
        sound_test_free(g_clip);
        g_clip = NULL;
        g_clip_frames = 0;
        g_pending_checks = 0;
    }
    bool pending = g_clip || g_clip_playing;
    void (*after)(void) = g_after_pending_check;
    g_after_pending_check = NULL;
    if (after) after();
    return pending;
}

unsigned muse_voice_owner(void) {
    return g_owner;
}

uint32_t muse_voice_clip_drops(void) {
    return g_drops;
}

muse_voice_clip_t muse_voice_request_clip(int16_t *pcm, size_t frames, unsigned owner, uint32_t drops,
                                          muse_voice_clip_fence_t fence, uint32_t token) {
    CHECK(pcm && frames && fence, "an empty or unfenced clip queued");
    g_clip_requests++;
    if (!g_supported) return MUSE_VOICE_CLIP_UNSUPPORTED;
    if (muse_voice_clip_muted()) return MUSE_VOICE_CLIP_MUTED;
    if (!fence(token)) return MUSE_VOICE_CLIP_FENCED;
    if (owner != g_owner) return MUSE_VOICE_CLIP_STALE;
    if (drops != g_drops) return MUSE_VOICE_CLIP_DROPPED;
    if (g_clip) {
        g_json_fail_next = g_json_fails_after_busy;
        return MUSE_VOICE_CLIP_BUSY;
    }
    g_clip = pcm;
    g_clip_frames = frames;
    g_clip_external = false;
    g_pending_checks = 0;
    g_queued_frames += frames;
    g_clip_fence = fence;
    g_clip_token = token;
    return MUSE_VOICE_CLIP_QUEUED;
}

bool muse_settings_speaker_on(void) {
    return g_speaker_on;
}

int muse_settings_volume(void) {
    return g_volume;
}

// ---- Cases -------------------------------------------------------------------

static void drop_clip(void) {
    sound_test_free(g_clip);
    g_clip = NULL;
    g_clip_frames = 0;
    g_clip_external = false;
}

// A talk press: the voice task drops the clip and counts a stop for good.
static void press_now(void) {
    drop_clip();
    g_drops++;
}

static void reset(size_t file_len) {
    drop_clip();
    cJSON_Delete(g_result);
    g_result = NULL;
    CHECK(!live_allocs(), "%d buffers leaked", live_allocs());
    g_alloc_calls = g_fail_alloc = 0;
    g_fail_big = g_fail_task = g_hold_task = g_job_waiting = false;
    g_file_len = file_len;
    g_frame_bytes = 64 * 1024;
    g_error_status = 0;
    g_ignore_range = false;
    g_drop_at = 0;
    g_drop_changes_session = false;
    g_stall_after = 1 << 30;
    g_change_after_request = 0;
    g_refuse_open = false;
    g_no_content_range = g_wrong_start = g_cr_star = false;
    g_cr_from = g_cr_until = g_short_body = 0;
    g_cr_star_total = 0;
    g_resize_at_request = 0;
    g_resize_to = 0;
    g_etag[0] = g_resize_etag[0] = '\0';
    g_quiet = g_clip_playing = false;
    g_decode_buf_size = 0;
    g_null_result_ok = g_json_fails_after_busy = g_json_fail_next = g_probe_busy = false;
    g_json_fail_in = 0;
    g_busy_at_answer = -1;
    g_change_session_at_us = 0;
    g_clip_held_until_us = g_press_at_us = 0;
    g_live = SESSION;
    memset(g_ranges, 0, sizeof(g_ranges));
    g_requests = g_cancels = g_frames_sent = 0;
    g_bytes_sent = 0;
    g_answering = false;
    g_path[0] = '\0';
    g_results = 0;
    g_not_mp3 = g_decode_oom = g_stream_oom = false;
    g_during_decode = NULL;
    g_on_result = NULL;
    g_decodes = 0;
    CHECK(!g_stream, "the decoder outlived its download");
    g_stream_pos = 0;
    g_mp3_frame = g_mp3_samples = 1;
    g_mp3_hold = g_id3 = 0;
    g_queued_frames = 0;
    g_pending_checks = 0;
    g_decode_deadline = 0;
    g_supported = g_speaker_on = true;
    g_volume = 50;
    g_owner = 5;
    g_clip_requests = 0;
    g_jobs = 0;
    memset(g_script, 0, sizeof(g_script));
    g_now_us = 1000000;
    g_psram_free = 8 * 1024 * 1024;
    g_avatar_held = g_avatar_frame = 0;
    g_avatar_yields = g_avatar_drops = 0;
}

static cJSON *params_with_path(const char *path) {
    cJSON *params = cJSON_CreateObject();
    if (path) cJSON_AddStringToObject(params, "path", path);
    return params;
}

// The command's own answer: {"_async": true} or a refusal.
static cJSON *command(cJSON *params) {
    cJSON *answer = sound_play_command(params, "req-42", GEN);
    cJSON_Delete(params);
    CHECK(answer, "on_ws_command must always get a result");
    return answer;
}

static bool is_async(const cJSON *answer) {
    return cJSON_IsTrue(cJSON_GetObjectItem(answer, "_async"));
}

// Starts sound.play and returns its one result.
static const cJSON *play(const char *path) {
    cJSON *answer = command(params_with_path(path));
    CHECK(is_async(answer), "%s refused: %s", path, cJSON_PrintUnformatted(answer));
    cJSON_Delete(answer);
    CHECK(g_results == 1 && g_result, "expected one result, got %d", g_results);
    CHECK(g_result_gen == GEN && !strcmp(g_result_id, "req-42"), "the result must carry the request's session and id");
    CHECK(!g_in_worker && !g_notes, "the worker waits again");
    return g_result;
}

static void expect_error(const cJSON *result, const char *code, const char *message) {
    CHECK(cJSON_IsFalse(cJSON_GetObjectItem(result, "ok")), "expected %s, got %s", code,
          cJSON_PrintUnformatted(result));
    const cJSON *error = cJSON_GetObjectItem(result, "error");
    const char *got_code = cJSON_GetStringValue(cJSON_GetObjectItem(error, "code"));
    const char *got = cJSON_GetStringValue(cJSON_GetObjectItem(error, "message"));
    CHECK(got_code && !strcmp(got_code, code), "expected code %s, got %s", code, got_code ? got_code : "none");
    // Only the message reaches Muse: it carries the code.
    char want[256];
    snprintf(want, sizeof(want), "%s: %s", code, message);
    CHECK(got && !strcmp(got, want), "expected message '%s', got '%s'", want, got ? got : "none");
}

static void expect_played(const cJSON *result, size_t bytes, bool truncated) {
    CHECK(cJSON_IsTrue(cJSON_GetObjectItem(result, "ok")), "expected success, got %s", cJSON_PrintUnformatted(result));
    const cJSON *payload = cJSON_GetObjectItem(result, "payload");
    size_t frames = file_frames(bytes);
    CHECK(cJSON_IsTrue(cJSON_GetObjectItem(payload, "queued")), "success means queued");
    CHECK(cJSON_GetObjectItem(payload, "bytes")->valuedouble == (double)bytes, "bytes %f of %zu", cJSON_GetObjectItem(payload, "bytes")->valuedouble, bytes);
    // Estimated from the first decode's rate: exact at a sample a byte, within a frame otherwise.
    long long ms = (long long)cJSON_GetObjectItem(payload, "duration_ms")->valuedouble;
    long long want_ms = (long long)(frames * 1000 / 16000);
    long long slack = g_mp3_frame == 1 && g_mp3_samples == 1 ? 0 : (long long)(g_mp3_samples * 1000 / 16000 + 1);
    CHECK(ms >= want_ms - slack && ms <= want_ms + slack, "duration_ms %lld of %lld", ms, want_ms);
    CHECK(cJSON_IsTrue(cJSON_GetObjectItem(payload, "truncated")) == truncated, "truncated should be %d", truncated);
    CHECK(g_queued_frames == frames, "queued %zu of %zu samples", g_queued_frames, frames);
    CHECK(g_decode_buf_size <= 192 * 1024, "segment buffer %zu bytes", g_decode_buf_size);
    for (int i = 0; i < g_requests; i++) CHECK(g_req_session[i] == SESSION, "request %d on another session", i);
}

// Not played, nothing queued and nothing left allocated but the result.
static void expect_dropped(void) {
    CHECK(!g_clip, "nothing may be queued");
    CHECK(!live_allocs(), "%d buffers leaked", live_allocs());
}

// Answered after the first segment queued; a later failure stops the stream.
static void expect_stopped(const cJSON *result, size_t queued) {
    CHECK(cJSON_IsTrue(cJSON_GetObjectItem(result, "ok")), "expected queued answer, got %s",
          cJSON_PrintUnformatted(result));
    CHECK(g_queued_frames == queued, "queued %zu of %zu samples", g_queued_frames, queued);
}

static void test_a_file_is_read_in_ranges_and_queued(void) {
    // One frame per range, and the same file in 1000-byte frames.
    for (int small = 0; small <= 1; small++) {
        reset(40000);
        if (small) g_frame_bytes = 1000;
        expect_played(play("workspace/chime.mp3"), 40000, false);
        CHECK(!strcmp(g_path, "/fs/raw/workspace/chime.mp3"), "path %s", g_path);
        CHECK(g_requests == 3, "expected 3 ranges, got %d", g_requests);
        CHECK(!strcmp(g_ranges[0], "bytes=0-16383") && !strcmp(g_ranges[1], "bytes=16384-32767")
              && !strcmp(g_ranges[2], "bytes=32768-49151"), "ranges %s %s %s", g_ranges[0], g_ranges[1],
              g_ranges[2]);
        CHECK(!g_cancels, "a complete reply needs no cancel");
        CHECK(live_allocs() == 1, "only the queued clip stays allocated");
    }
}

static void test_a_file_of_whole_ranges_ends_at_its_size(void) {
    // Content-Range's total: the second range is the last.
    reset(2 * MAX_BODY);
    expect_played(play("a.mp3"), 2 * MAX_BODY, false);
    CHECK(g_requests == 2, "the size says it's all there: %d requests", g_requests);
    // Without it, a third range finds the end: 416.
    reset(2 * MAX_BODY);
    g_no_content_range = true;
    // Without a size the answer names only the first segment fetched.
    expect_stopped(play("a.mp3"), 2 * MAX_BODY);
    CHECK(g_requests == 3 && !strcmp(g_ranges[2], "bytes=32768-49151"), "the third range finds the end");
}

static void test_content_range_holds_the_file_still(void) {
    // Replaced by a larger or a smaller file between two ranges: never spliced.
    static const size_t to[] = {50000, 10000, 32768};
    for (size_t i = 0; i < sizeof(to) / sizeof(to[0]); i++) {
        reset(40000);
        g_resize_at_request = 2;
        g_resize_to = to[i];
        // The first segment already queued and answered; the stream stops.
        expect_stopped(play("a.mp3"), MAX_BODY);
        CHECK(g_requests == 2 && g_decodes == 1, "stopped at the second range: %d requests", g_requests);
    }
    // A range that starts elsewhere, or a body shorter than the range it names.
    for (int short_body = 0; short_body <= 1; short_body++) {
        reset(40000);
        if (short_body) g_short_body = 1;
        else g_wrong_start = true;
        expect_error(play("a.mp3"), "download_failed", "the VM sent another part of the file than was asked for");
        CHECK(g_requests == 1 && !g_decodes, "stopped at the first range");
        expect_dropped();
    }
}

static void script(int request, int status, size_t pos, size_t end, const char *cr) {
    g_script[request] = (struct scripted_reply){true, status, pos, end, cr, NULL, NULL};
}

static void test_a_short_or_mislabelled_range_isnt_the_file(void) {
    // A 206 shorter than asked, with no size: the rest is asked for, not taken as the end.
    reset(40000);
    g_no_content_range = true;
    script(0, 206, 0, 1000, NULL);
    expect_stopped(play("a.mp3"), 40000);   // no size: the answer names the first segment
    // Content-Range must name the bytes that came, its end included.
    const char *ends[] = {"bytes 0-0/40000", "bytes 0-39999/40000"};
    for (size_t i = 0; i < sizeof(ends) / sizeof(ends[0]); i++) {
        reset(40000);
        script(0, 206, 0, MAX_BODY, ends[i]);
        expect_error(play("a.mp3"), "download_failed", "the VM sent another part of the file than was asked for");
        CHECK(!g_decodes, "nothing decoded");
        expect_dropped();
    }
    // A 200 shorter than its Content-Length, and a 416 naming bytes that weren't read.
    reset(40000);
    script(0, 200, 0, 1000, NULL);
    g_script[0].clen = "40000";
    expect_error(play("a.mp3"), "download_failed", "the VM sent another part of the file than was asked for");
    expect_dropped();
    reset(40000);
    g_cr_from = 2;
    script(1, 416, 0, 0, "bytes */40000");
    expect_stopped(play("a.mp3"), MAX_BODY);   // after the first segment: stops, never spliced
    // Once an ETag is seen every later range names it, the one it first appears on included.
    reset(40000);
    snprintf(g_etag, sizeof(g_etag), "\"v1\"");
    script(1, 206, MAX_BODY, 2 * MAX_BODY, "bytes 16384-32767/40000");
    g_script[1].etag = "";
    expect_stopped(play("a.mp3"), MAX_BODY);
    reset(40000);
    script(1, 206, MAX_BODY, 2 * MAX_BODY, "bytes 16384-32767/40000");
    g_script[1].etag = "\"v1\"";
    script(2, 206, 2 * MAX_BODY, 40000, "bytes 32768-39999/40000");
    g_script[2].etag = "\"v2\"";
    expect_stopped(play("a.mp3"), MAX_BODY);   // second segment never queues
}

static void test_a_daemon_that_ignores_range(void) {
    // Fine when the whole file comes in the first reply.
    reset(1000);
    g_ignore_range = true;
    expect_played(play("a.mp3"), 1000, false);
    CHECK(g_requests == 1, "a 200 is the whole file");
    // Not when it's more than was asked for.
    reset(MAX_BODY + 1);
    g_ignore_range = true;
    expect_error(play("a.mp3"), "download_failed", "the VM ignored Range and sent more than was asked for");
    CHECK(g_cancels == 1, "the rest of the reply is cancelled");
    expect_dropped();
}

static void test_a_missing_file_and_other_statuses(void) {
    reset(1000);
    g_error_status = 404;
    expect_error(play("nope.mp3"), "not_found", "no such file on this VM: check the path");
    CHECK(!g_decodes, "nothing to decode");
    expect_dropped();
    reset(1000);
    g_error_status = 500;
    expect_error(play("a.mp3"), "download_failed", "the VM answered HTTP 500");
    expect_dropped();
}

static void test_a_file_of_exactly_16_mb_plays_cut_at_600_s(void) {
    // Streamed in segments; the 600 s frame cap stops it well before 16 MB
    // of this 1-sample-per-byte file is fetched.
    reset(SOUND_CAP);
    expect_played(play("long.mp3"), SOUND_CAP, true);
    CHECK(g_queued_frames == MAX_FRAMES, "cut at 600 s: %zu frames", g_queued_frames);
    // Without Content-Range the answer names the first segment; same cut.
    reset(SOUND_CAP);
    g_no_content_range = true;
    expect_stopped(play("long.mp3"), MAX_FRAMES);
}

static void test_a_file_over_16_mb_is_refused(void) {
    static const size_t sizes[] = {SOUND_CAP + 1, SOUND_CAP + 100000};
    for (size_t i = 0; i < 2; i++) {
        reset(sizes[i]);
        expect_error(play("big.mp3"), "too_large", "the MP3 is over 16 MB: make it shorter or lower its bitrate");
        CHECK(g_requests == 1 && !g_decodes, "%d requests, %d decodes", g_requests, g_decodes);
        expect_dropped();
        reset(sizes[i]);
        g_no_content_range = true;
        expect_stopped(play("big.mp3"), MAX_FRAMES);
    }
}

static void test_the_cut_flag_says_what_the_decoder_did(void) {
    reset(MAX_FRAMES);   // exactly 600 s
    expect_played(play("a.mp3"), MAX_FRAMES, false);
    reset(MAX_FRAMES + 1);
    expect_played(play("a.mp3"), MAX_FRAMES + 1, true);
}

static void test_an_empty_file_or_not_an_mp3(void) {
    reset(0);
    expect_error(play("empty.mp3"), "empty", "the file is empty");
    CHECK(g_requests == 1 && !g_decodes, "416 at the start: nothing to decode");
    expect_dropped();
    reset(5000);
    g_not_mp3 = true;
    expect_error(play("a.txt"), "not_mp3", "it couldn't be decoded as MP3: save an MP3 file at 11 kHz or more");
    expect_dropped();   // the decoder's buffer too
}

static void test_paths_are_checked_before_anything_starts(void) {
    char longest[257];
    memset(longest, 'a', sizeof(longest) - 1);
    longest[256] = '\0';
    static const struct {
        const char *path;
        const char *message;
    } bad[] = {
        {NULL, "path is required: the MP3's path on this VM, e.g. workspace/chime.mp3"},
        {"", "path names no file: e.g. workspace/chime.mp3"},
        {"///", "path names no file: e.g. workspace/chime.mp3"},
        {"..", "path must not have a .. segment"},
        {"../x.mp3", "path must not have a .. segment"},
        {"/../x.mp3", "path must not have a .. segment"},
        {"a/..", "path must not have a .. segment"},
        {"a/../b.mp3", "path must not have a .. segment"},
        {"a//..//b.mp3", "path must not have a .. segment"},
        {"a\x01.mp3", "path has a control character"},
        {"a\tb.mp3", "path has a control character"},
        {"a\nb.mp3", "path has a control character"},
        {"a\x7f.mp3", "path has a control character"},
    };
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]) + 2; i++) {
        reset(100);
        cJSON *params;
        const char *message;
        if (i < sizeof(bad) / sizeof(bad[0])) {
            params = params_with_path(bad[i].path);
            message = bad[i].message;
        } else if (i == sizeof(bad) / sizeof(bad[0])) {
            params = params_with_path(longest);
            message = "path is too long: 255 characters at most";
        } else {
            params = cJSON_CreateObject();
            cJSON_AddNumberToObject(params, "path", 3);
            message = "path is required: the MP3's path on this VM, e.g. workspace/chime.mp3";
        }
        cJSON *answer = command(params);
        expect_error(answer, "bad_params", message);
        cJSON_Delete(answer);
        CHECK(!g_jobs && !g_requests && !g_alloc_calls, "a bad path starts nothing");
    }
    reset(100);
    cJSON *answer = sound_play_command(NULL, "req-42", GEN);   // no params at all
    expect_error(answer, "bad_params", "path is required: the MP3's path on this VM, e.g. workspace/chime.mp3");
    cJSON_Delete(answer);

    // Dots that aren't a .. segment, leading slashes and the longest path are fine.
    longest[255] = '\0';
    const char *good[] = {"a..b.mp3", "..a/b.mp3", "a/..b/c.mp3", "a/.../b.mp3", "./a.mp3", longest};
    for (size_t i = 0; i < sizeof(good) / sizeof(good[0]); i++) {
        reset(100);
        expect_played(play(good[i]), 100, false);
    }
    reset(100);
    expect_played(play("///workspace/x.mp3"), 100, false);
    CHECK(!strcmp(g_path, "/fs/raw/workspace/x.mp3"), "leading slashes are dropped: %s", g_path);
    reset(100);
    expect_played(play("my sound #1.mp3"), 100, false);
    CHECK(!strcmp(g_path, "/fs/raw/my%20sound%20%231.mp3"), "percent-encoded: %s", g_path);
}

static void test_one_download_at_a_time(void) {
    reset(100);
    g_hold_task = true;
    cJSON *first = command(params_with_path("a.mp3"));
    CHECK(is_async(first), "the first starts");
    cJSON_Delete(first);
    cJSON *second = command(params_with_path("b.mp3"));
    expect_error(second, "busy", "a sound is still downloading: try again in a moment");
    cJSON_Delete(second);
    CHECK(g_jobs == 1 && g_job_waiting, "the second hands the worker nothing");
    g_hold_task = false;
    run_worker();   // the first runs to its end
    CHECK(g_results == 1, "the first answers once");
    expect_played(g_result, 100, false);
    cJSON_Delete(g_result);
    g_result = NULL;
    g_results = 0;
    drop_clip();
    g_queued_frames = 0;
    expect_played(play("c.mp3"), 100, false);   // free again
}

static void finish_the_held_download(void) {
    g_hold_task = false;
    run_worker();   // its sound queued, the worker free again
}

static void test_a_download_finishing_as_a_request_looks_starts_no_second(void) {
    // The first download queues its sound and frees the worker just after the second request looked at the
    // clip slot: the second still downloads nothing while that sound waits.
    reset(100);
    g_hold_task = true;
    cJSON *first = command(params_with_path("a.mp3"));
    CHECK(is_async(first), "the first starts");
    cJSON_Delete(first);
    g_after_pending_check = finish_the_held_download;
    cJSON *second = command(params_with_path("b.mp3"));
    CHECK(!is_async(second), "a second download starts while the first sound waits");
    cJSON_Delete(second);
    if (g_after_pending_check) {   // looked at the slot only under its reservation, which the first still held
        g_after_pending_check = NULL;
        finish_the_held_download();
    }
    CHECK(g_jobs == 1 && g_clip, "%u downloads", g_jobs);
}

static void test_muted_or_no_speaker_is_refused_up_front(void) {
    for (int i = 0; i < 4; i++) {
        reset(100);
        if (i == 0) g_speaker_on = false;
        if (i == 1) g_volume = 0;
        if (i == 2) g_supported = false;
        if (i == 3) g_quiet = true;   // face down
        cJSON *answer = command(params_with_path("a.mp3"));
        if (i != 2) {
            expect_error(answer, "muted", "the gadget's speaker is off, at volume 0 or quiet face down: ask the user to turn it up");
        } else {
            expect_error(answer, "unsupported", "this gadget's speaker isn't available");
        }
        cJSON_Delete(answer);
        CHECK(!g_jobs && !g_requests && !g_alloc_calls, "a refusal starts nothing");
    }
}

static void fill_the_clip_slot(void);

static void test_refused_up_front_while_a_sound_waits_or_plays(void) {
    // Its download would hold a second sound's PSRAM beside the first.
    for (int playing = 0; playing <= 1; playing++) {
        reset(100);
        if (playing) g_clip_playing = true;
        else fill_the_clip_slot();
        cJSON *answer = command(params_with_path("a.mp3"));
        expect_error(answer, "busy", "another sound is playing or waiting to play: try again when it ends");
        cJSON_Delete(answer);
        CHECK(!g_jobs && !g_requests, "refused before any job or request");
        drop_clip();
    }
}

static void test_no_memory_for_the_answer_starts_nothing(void) {
    // {"_async": true} can't be had: no job either, so the only answer is the refusal.
    reset(100);
    cJSON *params = params_with_path("a.mp3");
    g_json_fail_next = true;
    cJSON *answer = sound_play_command(params, "req-42", GEN);
    cJSON_Delete(params);
    CHECK(answer, "an answer");
    expect_error(answer, "out_of_memory", "the gadget couldn't start the download");
    cJSON_Delete(answer);
    CHECK(!g_jobs && !g_results && !g_requests && !live_allocs(), "no job, no result, nothing kept");
    expect_played(play("a.mp3"), 100, false);   // the busy flag went back
}

static void test_once_sized_every_range_must_say_so(void) {
    // The first range gave the size; the second comes without Content-Range and with half its body.
    reset(40000);
    g_cr_until = 1;
    g_short_body = 2;
    expect_stopped(play("a.mp3"), MAX_BODY);
    CHECK(g_requests == 2 && g_decodes == 1, "stopped at the second range");
    // Content-Range first on the second range, "bytes */100": less than was read already.
    reset(40000);
    g_cr_from = 2;
    g_cr_star = true;
    g_cr_star_total = 100;
    expect_stopped(play("a.mp3"), MAX_BODY);
    CHECK(g_requests == 2 && g_decodes == 1, "stopped at the second range");
}

static void test_an_etag_holds_a_same_size_file_still(void) {
    // Replaced by one of the same size between ranges: its 206 names the new ETag, and the Link session stays up (a
    // whole file in reply, as If-Range would get, comes in a frame larger than the session takes).
    reset(40000);
    snprintf(g_etag, sizeof(g_etag), "\"v1\"");
    g_resize_at_request = 2;
    g_resize_to = 40000;
    snprintf(g_resize_etag, sizeof(g_resize_etag), "\"v2\"");
    expect_stopped(play("a.mp3"), MAX_BODY);
    CHECK(g_live == SESSION, "the Link session ended");
    CHECK(g_requests == 2 && g_decodes == 1, "stopped at the second range");
    // Replaced by a larger one between ranges: it changed, it isn't too large, and the Link session stays up.
    reset(40000);
    snprintf(g_etag, sizeof(g_etag), "\"v1\"");
    g_resize_at_request = 2;
    g_resize_to = 100000;
    snprintf(g_resize_etag, sizeof(g_resize_etag), "\"v2\"");
    expect_stopped(play("a.mp3"), MAX_BODY);
    CHECK(g_live == SESSION, "the Link session ended");
    CHECK(g_requests == 2 && g_decodes == 1, "stopped at the second range");
    // Replaced mid-stream without Content-Range: the new ETag stops the
    // stream; what already queued stands.
    reset(SOUND_CAP);
    g_no_content_range = true;
    snprintf(g_etag, sizeof(g_etag), "\"v1\"");
    g_resize_at_request = 33;
    g_resize_to = 1000;
    snprintf(g_resize_etag, sizeof(g_resize_etag), "\"v2\"");
    expect_stopped(play("a.mp3"), 16384 + 7 * 64000);
    CHECK(g_live == SESSION, "the Link session ended");
    CHECK(g_requests == 33 && g_decodes == 8, "stopped at the changed range");
    // Unchanged, every range after the first names it, and it plays.
    reset(40000);
    snprintf(g_etag, sizeof(g_etag), "\"v1\"");
    expect_played(play("a.mp3"), 40000, false);
}

static void change_session(void) {
    g_live++;
}

static void change_owner(void) {
    g_owner++;
}

static void mute(void) {
    g_speaker_on = false;
}

static void start_a_call(void) {
    g_drops++;   // muse_voice_clip_call_started(), as a talk press's drop does
}

static void fill_the_clip_slot(void) {
    g_clip = sound_test_malloc(2);
    g_clip_frames = 1;
    g_clip_external = true;
}

static void test_a_session_change_drops_the_work(void) {
    // Between two ranges: no request goes on the new session.
    reset(40000);
    g_change_after_request = 1;
    expect_error(play("a.mp3"), "session_changed", "the gadget's connection changed: nothing was played");
    CHECK(g_requests == 1, "no range on the new session: %d requests", g_requests);
    CHECK(!g_decodes, "nothing decoded");
    expect_dropped();
    // In the middle of a reply, the stream ending with it.
    reset(40000);
    g_drop_at = 20000;
    g_drop_changes_session = true;
    expect_stopped(play("a.mp3"), MAX_BODY);
    CHECK(g_requests == 2 && g_decodes == 1, "the stream stops with the session");
    // While it decodes: a sound decoded for the old session never queues.
    reset(40000);
    g_during_decode = change_session;
    expect_error(play("a.mp3"), "session_changed", "the gadget's connection changed: nothing was played");
    CHECK(g_decodes == 1 && g_clip_requests == 1, "refused by its fence");
    expect_dropped();
    // No session open when it's asked.
    reset(100);
    g_live = 0;
    cJSON *answer = command(params_with_path("a.mp3"));
    expect_error(answer, "session_changed", "the gadget's connection changed: nothing was played");
    cJSON_Delete(answer);
    CHECK(!g_jobs, "nothing starts");
    // While it waits on a reply that never comes: it stops at once, not at the deadline.
    reset(40000);
    g_stall_after = 0;
    g_change_session_at_us = g_now_us + 100000;
    int64_t start = g_now_us;
    expect_error(play("a.mp3"), "session_changed", "the gadget's connection changed: nothing was played");
    CHECK(g_now_us - start < 200000 && g_cancels == 1, "stopped after %lld ms, %d cancels",
          (long long)((g_now_us - start) / 1000), g_cancels);
    expect_dropped();
    // Once queued, the clip's fence is its session: the voice task stops it when that session goes.
    reset(1000);
    expect_played(play("a.mp3"), 1000, false);
    CHECK(g_clip_fence(g_clip_token), "the session that asked is still the one open");
    g_live++;
    CHECK(!g_clip_fence(g_clip_token), "another session fails the clip's fence");
}

static void take_56_s(void) {
    g_now_us += 56 * 1000000LL;
}

static void test_a_sound_ready_too_late_is_never_queued(void) {
    // Muse gives up at timeout_ms (60 s): a first segment queued after
    // 55 s would play unasked for.
    reset(40000);
    g_during_decode = take_56_s;
    expect_error(play("a.mp3"), "timed_out", "the sound took too long to get ready: nothing was played");
    CHECK(!g_clip_requests, "never offered to the voice task");
    CHECK(g_decode_deadline > 1000000 + 29 * 1000000LL && g_decode_deadline < 1000000 + 31 * 1000000LL, "decode deadline %lld", (long long)g_decode_deadline);
    expect_dropped();
    // The fetches before the answer have 45 s from when Muse asked, so a late worker doesn't get a fresh one.
    reset(40000);
    g_hold_task = true;
    g_stall_after = 0;
    cJSON *answer = command(params_with_path("a.mp3"));
    cJSON_Delete(answer);
    g_now_us += 30 * 1000000LL;
    g_hold_task = false;
    run_worker();
    expect_error(g_result, "download_failed", "the download timed out");
    CHECK(g_now_us > 1000000 + 44 * 1000000LL && g_now_us < 1000000 + 46 * 1000000LL, "answered at %lld ms", (long long)((g_now_us - 1000000) / 1000));
    expect_dropped();
}

static void test_a_decoder_out_of_memory_is_not_called_not_mp3(void) {
    reset(5000);
    g_decode_oom = true;
    expect_error(play("a.mp3"), "out_of_memory", "the gadget couldn't allocate the sound");
    expect_dropped();
}

static void test_one_worker_does_every_download(void) {
    CHECK(g_workers == 1, "%u workers started", g_workers);
    CHECK(g_worker_stack == 6144 && (g_worker_caps & MALLOC_CAP_SPIRAM), "its %u-byte stack goes in PSRAM",
          g_worker_stack);
}

static void test_an_owner_change_or_mute_while_it_decodes(void) {
    reset(40000);
    g_during_decode = change_owner;
    expect_error(play("a.mp3"), "owner_changed", "the gadget changed hands: nothing was played");
    expect_dropped();
    reset(40000);
    g_during_decode = mute;
    expect_error(play("a.mp3"), "muted", "the gadget's speaker is off, at volume 0 or quiet face down: ask the user to turn it up");
    expect_dropped();
    reset(40000);
    g_during_decode = fill_the_clip_slot;
    expect_error(play("a.mp3"), "busy", "another sound is playing or waiting to play: try again when it ends");
    drop_clip();
    expect_dropped();
    // Refused, and no memory for the answer: no answer, never one saying it's queued.
    reset(40000);
    g_during_decode = fill_the_clip_slot;
    g_json_fails_after_busy = g_null_result_ok = true;
    cJSON *answer = command(params_with_path("a.mp3"));
    CHECK(is_async(answer), "started");
    cJSON_Delete(answer);
    CHECK(g_results == 1 && !g_result, "expected no answer, got %s",
          g_result ? cJSON_PrintUnformatted(g_result) : "none");
    drop_clip();
    expect_dropped();
}

static void test_a_call_or_a_press_while_it_gets_ready(void) {
    // Started after it was asked for: it's never queued, so it can't play once the call or the turn is over.
    reset(40000);
    g_during_decode = start_a_call;
    expect_error(play("a.mp3"), "interrupted",
                 "a talk press, a call or a mute came while it got ready: nothing was played");
    CHECK(g_decodes == 1 && g_clip_requests == 1, "refused as it was offered");
    expect_dropped();
    // One before it was asked for leaves it alone.
    reset(40000);
    start_a_call();
    expect_played(play("a.mp3"), 40000, false);
}

static void fail_the_next_json(void) {
    g_json_fail_next = true;
}

static void test_a_sound_is_queued_only_with_its_answer(void) {
    // Its answer can't be made: nothing plays (Muse would wait it out, and might ask again, while it played).
    reset(100);
    g_during_decode = fail_the_next_json;
    expect_error(play("a.mp3"), "out_of_memory", "the gadget couldn't allocate the answer: nothing was played");
    expect_dropped();
}

static void test_an_error_answer_is_whole_or_none(void) {
    // Each cJSON allocation failing in turn: a complete error, or none at all.
    for (int k = 1; k <= 12; k++) {
        reset(100);
        g_json_fail_in = k;
        cJSON *answer = sound_play_command(NULL, "req-42", GEN);
        if (answer) {
            expect_error(answer, "bad_params",
                         "path is required: the MP3's path on this VM, e.g. workspace/chime.mp3");
        }
        cJSON_Delete(answer);
    }
}

static void test_busy_clears_before_the_answer(void) {
    // Muse may ask again the moment it has an answer: that call starts.
    reset(100);
    g_probe_busy = true;
    expect_played(play("a.mp3"), 100, false);
    CHECK(g_busy_at_answer == 0, "still busy when the answer went");
}

static void test_a_stalled_or_dropped_download(void) {
    reset(40000);
    g_stall_after = 1;
    int64_t start = g_now_us;
    expect_stopped(play("a.mp3"), MAX_BODY);
    CHECK(g_now_us - start >= 45 * 1000000LL && g_now_us - start < 47 * 1000000LL, "gave up after %lld ms",
          (long long)((g_now_us - start) / 1000));
    CHECK(g_cancels == 1, "the stalled request is cancelled");
    // A frame of the timed-out request that comes late is dropped, its buffer gone.
    g_stall_after = 1 << 30;
    g_answering = true;
    vm_tick();
    CHECK(g_results == 1, "one result");

    reset(40000);
    g_drop_at = 20000;
    expect_stopped(play("a.mp3"), MAX_BODY);

    reset(40000);
    g_refuse_open = true;
    expect_error(play("a.mp3"), "download_failed", "couldn't send the request to the VM");
    expect_dropped();
}

static void test_failures_to_start_or_allocate(void) {
    // The worker can't start (it starts at the first sound.play): refused, and the next one starts it.
    reset(100);
    g_fail_task = true;
    cJSON *answer = command(params_with_path("a.mp3"));
    expect_error(answer, "out_of_memory", "the gadget couldn't start the download");
    cJSON_Delete(answer);
    CHECK(!g_workers && !g_jobs, "no worker, no job");
    expect_dropped();
    g_fail_task = false;
    expect_played(play("a.mp3"), 100, false);   // the busy flag went back
    CHECK(g_workers == 1, "the worker started");

    reset(100);
    g_fail_alloc = 1;   // the job
    answer = command(params_with_path("a.mp3"));
    expect_error(answer, "out_of_memory", "the gadget couldn't allocate the download");
    cJSON_Delete(answer);
    expect_played(play("a.mp3"), 100, false);

    reset(100);
    g_fail_big = true;
    expect_error(play("a.mp3"), "out_of_memory", "the gadget couldn't allocate the download");
    CHECK(!g_requests, "no download without a buffer");
    expect_dropped();
}

static void test_an_avatar_clip_steps_aside_only_when_its_memory_helps(void) {
    // Playing online, a clip leaves room for the decoder but not the first
    // segment's buffers too: it yields there, and the yield is paired once the
    // stream ends.
    reset(1000);
    g_psram_free = 200000;
    g_avatar_held = 400000;
    expect_played(play("a.mp3"), 1000, false);
    CHECK(!g_avatar_yields && !g_avatar_held, "yielded once and paired");
    // A decoder failure pairs it too, and the kept frame goes only when needed.
    reset(1000);
    g_psram_free = 50000;
    g_avatar_held = 100000;
    g_avatar_frame = 400000;
    g_decode_oom = true;
    expect_error(play("a.mp3"), "out_of_memory", "the gadget couldn't allocate the sound");
    CHECK(!g_avatar_yields && g_avatar_drops == 1, "failed decode: frame dropped, yield paired");
    expect_dropped();
    // Room already, or none even without the clip: it isn't stopped for nothing.
    reset(1000);
    g_avatar_held = 400000;
    expect_played(play("a.mp3"), 1000, false);
    CHECK(g_avatar_held == 400000, "no yield with room to spare");
    reset(1000);
    g_psram_free = 100000;
    g_avatar_held = 100000;
    g_fail_big = true;
    expect_error(play("a.mp3"), "out_of_memory", "the gadget couldn't allocate the download");
    CHECK(g_avatar_held == 100000 && !g_avatar_yields, "no yield when it can't fit either way");
    expect_dropped();
}

static void test_a_segment_holding_more_than_a_decode_takes_loses_none(void) {
    // A 16 kb/s, 16 kHz MPEG-2 file of 14,400 bytes: 200 frames of 72 bytes, 576 samples each, 7.2 s, all in the
    // first range. A decode takes 6 s of it; the last 1.2 s is decoded next, not skipped.
    reset(14400);
    g_mp3_frame = 72;
    g_mp3_samples = 576;
    g_mp3_hold = MUSE_CHAT_MP3_HOLD;
    expect_played(play("voice.mp3"), 14400, false);
    CHECK(g_queued_frames == 200 * 576 && g_decodes == 2 && g_requests == 1, "%zu samples in %d decodes, %d ranges",
          g_queued_frames, g_decodes, g_requests);
    // Unsized, a 16 MB file of 8 kb/s frames: its first segment holds 16 s, and nothing is lost up to the 600 s
    // cut, nor fetched much past it.
    reset(SOUND_CAP);
    g_no_content_range = true;
    g_mp3_frame = 36;
    g_mp3_samples = 576;
    g_mp3_hold = MUSE_CHAT_MP3_HOLD;
    expect_stopped(play("talk.mp3"), MAX_FRAMES);
    CHECK(g_stream_pos <= (MAX_FRAMES / 576 + 1) * 36 + MUSE_CHAT_MP3_HOLD + 2 * 8192, "fetched %zu bytes for 600 s",
          g_stream_pos);
}

static void test_frames_cut_by_a_segments_end_decode_whole(void) {
    // 128 kb/s at 44.1 kHz: 417-byte frames of ~418 samples once resampled. Segments end inside frames; each one's
    // cut frame and its held-back tail go first in the next decode (the fake checks every byte comes once, in order).
    for (int unsized = 0; unsized <= 1; unsized++) {
        reset(200000);
        g_no_content_range = unsized;
        g_mp3_frame = 417;
        g_mp3_samples = 418;
        g_mp3_hold = MUSE_CHAT_MP3_HOLD;
        const cJSON *result = play("song.mp3");
        if (unsized) {
            expect_stopped(result, file_frames(200000));
        } else {
            expect_played(result, 200000, false);
        }
        CHECK(g_queued_frames == 200000 / 417 * 418, "queued %zu samples", g_queued_frames);
        CHECK(g_decodes >= 4, "%d decodes: segments, not the whole file", g_decodes);
    }
}

static void test_32_bit_products_dont_wrap(void) {
    // 256 kb/s: 2 bytes a sample. A 128,000-byte segment times 64,000 and the rest of a 1 MB file times the first
    // decode's 8,192 samples both pass 2^32, as they would in the chip's 32-bit size_t: segments stay 4 s and the
    // duration right.
    reset(1024 * 1024);
    g_mp3_frame = 2;
    expect_played(play("a.mp3"), 1024 * 1024, false);
    CHECK(g_decode_lens[0] == 16384, "first decode %zu bytes", g_decode_lens[0]);
    for (int i = 1; i < g_decodes - 1; i++) {
        CHECK(g_decode_lens[i] == 128000, "decode %d: %zu bytes, not 4 s of them", i, g_decode_lens[i]);
    }
    // And 600 s in ms: 9,600,000 * 1000 passes 2^32 too (a file of exactly 16 MB, cut at 600 s, below).
    reset(SOUND_CAP);
    g_mp3_frame = 2;   // 16 MB is 524 s at this rate
    expect_played(play("long.mp3"), SOUND_CAP, false);
}

static void test_the_unsized_past_cap_probe(void) {
    // 2 bytes a sample: 16 MB is under 600 s, so the cap is what stops it. Without Content-Range, a one-byte probe
    // past 16 MB finds the end (416): all of it plays.
    reset(SOUND_CAP);
    g_no_content_range = true;
    g_mp3_frame = 2;
    expect_stopped(play("long.mp3"), SOUND_CAP / 2);
    CHECK(!strcmp(g_ranges[g_requests - 1], "bytes=16777216-16777216"), "last range %s", g_ranges[g_requests - 1]);
    // One byte more: the probe finds it, and the stream stops there, too large; what queued before stands.
    reset(SOUND_CAP + 1);
    g_no_content_range = true;
    g_mp3_frame = 2;
    const cJSON *result = play("long.mp3");
    CHECK(cJSON_IsTrue(cJSON_GetObjectItem(result, "ok")), "answered before: %s", cJSON_PrintUnformatted(result));
    CHECK(!strcmp(g_ranges[g_requests - 1], "bytes=16777216-16777216"), "last range %s", g_ranges[g_requests - 1]);
    CHECK(g_queued_frames > 0 && g_queued_frames < SOUND_CAP / 2, "queued %zu samples", g_queued_frames);
}

static void test_a_large_id3v2_tag_is_skipped_not_fetched(void) {
    // A 300 KB tag (cover art) before 40,000 bytes of frames. Sized, the first range shows its size and the next
    // starts past it; the decoder never sees the rest of it.
    reset(300000 + 40000);
    g_id3 = 300000;
    expect_played(play("song.mp3"), 340000, false);
    CHECK(g_queued_frames == 40000, "queued %zu samples", g_queued_frames);
    CHECK(!strncmp(g_ranges[1], "bytes=300000-", 13) && g_requests <= 5, "%d ranges, the second %s", g_requests,
          g_ranges[1]);
    // A tag running past the end: nothing to play, and nothing fetched past the first range.
    reset(100000);
    g_id3 = 200000;
    expect_error(play("art.mp3"), "not_mp3", "it couldn't be decoded as MP3: save an MP3 file at 11 kHz or more");
    CHECK(g_requests == 1, "%d ranges", g_requests);
    expect_dropped();
    // Unsized, its bytes come and the decoder skips them by its size: every frame after it plays.
    reset(300000 + 40000);
    g_id3 = 300000;
    g_no_content_range = true;
    expect_stopped(play("song.mp3"), 40000);
}

static void test_not_an_mp3_stops_after_32_kb_not_16_mb(void) {
    // What's searched without a frame counts across segments: a 16 MB file that isn't MP3 is refused after a few
    // ranges, not fetched to its end.
    reset(SOUND_CAP);
    g_not_mp3 = true;
    g_mp3_hold = MUSE_CHAT_MP3_HOLD;
    expect_error(play("a.wav"), "not_mp3", "it couldn't be decoded as MP3: save an MP3 file at 11 kHz or more");
    CHECK(g_requests <= 4, "%d ranges for a file that isn't MP3", g_requests);
    expect_dropped();
}

static int g_yields_at[64];
static void note_yields(void) {
    if (g_decodes <= 64) g_yields_at[g_decodes - 1] = g_avatar_yields;
}

static void test_an_avatar_yield_holds_through_the_stream_and_is_paired_once(void) {
    // The first segment fits beside the clip; the second's larger buffer doesn't: the yield taken there holds
    // through the rest of the stream (the clip doesn't restart under it) and is paired once, at its end.
    reset(200000);
    g_psram_free = 300000;
    g_avatar_held = 100000;
    g_during_decode = note_yields;
    expect_played(play("a.mp3"), 200000, false);
    CHECK(g_decodes == 4 && !g_yields_at[0] && g_yields_at[1] == 1 && g_yields_at[2] == 1 && g_yields_at[3] == 1,
          "yields at each decode: %d %d %d %d", g_yields_at[0], g_yields_at[1], g_yields_at[2], g_yields_at[3]);
    CHECK(!g_avatar_yields, "%d yields left: the avatar can't restart", g_avatar_yields);
    // Taken for the first segment, it holds through every later one too, then goes.
    reset(200000);
    g_psram_free = 200000;
    g_avatar_held = 400000;
    g_during_decode = note_yields;
    expect_played(play("a.mp3"), 200000, false);
    CHECK(g_yields_at[0] == 1 && g_yields_at[3] == 1 && !g_avatar_yields, "yields %d %d, %d left", g_yields_at[0],
          g_yields_at[3], g_avatar_yields);
    // A stream that stops after its answer (the session drops in the second segment) pairs it too.
    reset(200000);
    g_psram_free = 300000;
    g_avatar_held = 100000;
    g_drop_at = 40000;
    expect_stopped(play("a.mp3"), 16384);
    CHECK(!g_avatar_yields, "%d yields left", g_avatar_yields);
}

static cJSON *g_third;
static char g_answered[4][16];
static int g_nanswered;

static void ask_a_third_while_it_decodes(void) {
    g_during_decode = NULL;
    cJSON *params = params_with_path("c.mp3");
    g_third = sound_play_command(params, "req-c", GEN);
    cJSON_Delete(params);
}

static void on_result_ask_again(const char *request_id, cJSON *result) {
    CHECK(g_nanswered < 4, "too many results");
    snprintf(g_answered[g_nanswered++], sizeof(g_answered[0]), "%s", request_id);
    CHECK(cJSON_IsTrue(cJSON_GetObjectItem(result, "ok")), "%s: %s", request_id, cJSON_PrintUnformatted(result));
    cJSON_Delete(result);
    if (strcmp(request_id, "req-42")) return;
    // The one-segment sound answered, its reservation already free: Muse asks for another, which waits for the
    // worker, and while that one decodes, a third.
    drop_clip();
    g_hold_task = true;
    cJSON *params = params_with_path("b.mp3");
    cJSON *second = sound_play_command(params, "req-b", GEN);
    cJSON_Delete(params);
    CHECK(is_async(second), "the second refused: %s", cJSON_PrintUnformatted(second));
    cJSON_Delete(second);
    g_during_decode = ask_a_third_while_it_decodes;
}

static void test_a_one_segment_sound_frees_the_reservation_once(void) {
    // Freed before its answer and never again: the second sound's reservation holds while it downloads.
    reset(100);
    g_on_result = on_result_ask_again;
    g_nanswered = 0;
    g_third = NULL;
    cJSON *answer = command(params_with_path("a.mp3"));
    CHECK(is_async(answer), "the first refused");
    cJSON_Delete(answer);
    CHECK(!g_in_worker && !g_notes, "the worker waits again");
    CHECK(g_third, "no third asked");
    expect_error(g_third, "busy", "a sound is still downloading: try again in a moment");
    cJSON_Delete(g_third);
    g_third = NULL;
    CHECK(g_nanswered == 2 && !strcmp(g_answered[0], "req-42") && !strcmp(g_answered[1], "req-b") && g_jobs == 2,
          "%d answers, %u jobs", g_nanswered, g_jobs);
}

static void test_each_allocation_of_a_download_failing(void) {
    // Its URL, its decoder, its segment buffer (a realloc of NULL, which fails as a malloc would) and its sound:
    // out of memory, nothing kept.
    static const char *const messages[] = {
        "the gadget couldn't allocate the download", "the gadget couldn't allocate the download",
        "the gadget couldn't allocate the download", "the gadget couldn't allocate the sound",
    };
    for (unsigned k = 0; k < sizeof(messages) / sizeof(messages[0]); k++) {
        reset(100);
        g_fail_alloc = 2 + k;   // the job is the first
        expect_error(play("a.mp3"), "out_of_memory", messages[k]);
        CHECK(k < 3 ? !g_requests : g_requests == 1, "allocation %u: %d requests", 2 + k, g_requests);
        expect_dropped();
    }
    reset(100);
    g_stream_oom = true;
    expect_error(play("a.mp3"), "out_of_memory", "the gadget couldn't allocate the download");
    expect_dropped();
}

static void test_a_segment_waits_out_a_call_holding_the_one_before(void) {
    // The 7.2 s file during an established call with two minutes left (calls run up to 900 s by default): its
    // first segment waits the call out, and so does the next, which plays after it, whole.
    static const int64_t holds_s[] = {120, 900};
    for (size_t i = 0; i < sizeof(holds_s) / sizeof(holds_s[0]); i++) {
        reset(14400);
        g_mp3_frame = 72;
        g_mp3_samples = 576;
        g_mp3_hold = MUSE_CHAT_MP3_HOLD;
        int64_t start = g_now_us;
        g_clip_held_until_us = start + holds_s[i] * 1000000LL;
        expect_played(play("voice.mp3"), 14400, false);
        CHECK(g_queued_frames == 200 * 576 && g_now_us >= g_clip_held_until_us, "queued %zu samples after %lld s",
              g_queued_frames, (long long)((g_now_us - start) / 1000000));
    }
    // A talk press while it waits stops the sound for good: the rest isn't queued after the call, and the wait
    // ends at the press, not the call's end.
    reset(14400);
    g_mp3_frame = 72;
    g_mp3_samples = 576;
    g_mp3_hold = MUSE_CHAT_MP3_HOLD;
    int64_t start = g_now_us;
    g_clip_held_until_us = start + 120 * 1000000LL;
    g_press_at_us = start + 30 * 1000000LL;
    expect_stopped(play("voice.mp3"), 166 * 576);
    CHECK(!g_clip && g_now_us < start + 31 * 1000000LL, "the wait went on %lld s past the press",
          (long long)((g_now_us - start) / 1000000) - 30);
    expect_dropped();
}

int main(void) {
    cJSON_Hooks hooks = {json_malloc, free};
    cJSON_InitHooks(&hooks);
    test_failures_to_start_or_allocate();   // first: the worker isn't started yet
    test_a_file_is_read_in_ranges_and_queued();
    test_a_file_of_whole_ranges_ends_at_its_size();
    test_content_range_holds_the_file_still();
    test_once_sized_every_range_must_say_so();
    test_a_short_or_mislabelled_range_isnt_the_file();
    test_an_etag_holds_a_same_size_file_still();
    test_a_daemon_that_ignores_range();
    test_a_missing_file_and_other_statuses();
    test_a_file_of_exactly_16_mb_plays_cut_at_600_s();
    test_a_file_over_16_mb_is_refused();
    test_the_cut_flag_says_what_the_decoder_did();
    test_an_empty_file_or_not_an_mp3();
    test_paths_are_checked_before_anything_starts();
    test_one_download_at_a_time();
    test_a_download_finishing_as_a_request_looks_starts_no_second();
    test_muted_or_no_speaker_is_refused_up_front();
    test_refused_up_front_while_a_sound_waits_or_plays();
    test_no_memory_for_the_answer_starts_nothing();
    test_a_session_change_drops_the_work();
    test_an_owner_change_or_mute_while_it_decodes();
    test_a_call_or_a_press_while_it_gets_ready();
    test_a_stalled_or_dropped_download();
    test_a_sound_ready_too_late_is_never_queued();
    test_a_decoder_out_of_memory_is_not_called_not_mp3();
    test_one_worker_does_every_download();
    test_busy_clears_before_the_answer();
    test_a_sound_is_queued_only_with_its_answer();
    test_an_error_answer_is_whole_or_none();
    test_an_avatar_clip_steps_aside_only_when_its_memory_helps();
    test_a_segment_holding_more_than_a_decode_takes_loses_none();
    test_frames_cut_by_a_segments_end_decode_whole();
    test_32_bit_products_dont_wrap();
    test_the_unsized_past_cap_probe();
    test_a_large_id3v2_tag_is_skipped_not_fetched();
    test_not_an_mp3_stops_after_32_kb_not_16_mb();
    test_an_avatar_yield_holds_through_the_stream_and_is_paired_once();
    test_a_one_segment_sound_frees_the_reservation_once();
    test_each_allocation_of_a_download_failing();
    test_a_segment_waits_out_a_call_holding_the_one_before();
    reset(0);
    puts("sound_play harness: ok");
    return 0;
}
