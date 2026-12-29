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
 * sound.play (sound_play.h). Logs on link.sound: sizes and timings, never the
 * audio or the path. One download at a time.
 */

#include "sound_play.h"

#include "sdkconfig.h"

#if CONFIG_MUSE_SOUND_PLAY

#include <stdarg.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mg_face_core.h"
#include "muse_chat.h"
#if CONFIG_MUSE_AVATAR_ANIMATIONS
#include "muse_avatar_motion.h"
#endif
#include "muse_voice.h"
#include "vm_file_path.h"

#define TAG "link.sound"
#define SOUND_MAX_BYTES (16 * 1024 * 1024)  /* guard only: streamed, peak does not grow with the file */
#define SOUND_RATE 16000                    /* the decoder's output, mono */
#define SOUND_MAX_S 600                     /* decoded cap; streamed, never resident */
#define SOUND_MAX_FRAMES ((size_t)SOUND_RATE * SOUND_MAX_S)
#define SOUND_PATH_MAX 255
#define SOUND_TIMEOUT_US (45 * 1000000LL)   /* every fetch before the answer, from when it was asked */
#define SOUND_ANSWER_US (55 * 1000000LL)    /* queued by then, or not at all: inside timeout_ms (60 s) */
#define SOUND_SEGMENT_US (45 * 1000000LL)   /* each later segment's fetch */
#define SOUND_DECODE_US (30 * 1000000LL)    /* each decode */
#define SOUND_POLL_MS 20
#define SOUND_TASK_STACK 6144
#define SOUND_DECODE_WORKSPACE (64 * 1024)   /* its task, decoder and frame buffers */
#define SOUND_SEG_FRAMES (SOUND_RATE * 4)   /* a segment: about 4 s at the rate the last decode measured */
#define SOUND_SEG_CAP (SOUND_RATE * 6)      /* one decode's most */
#define SOUND_SEG_BYTES_FIRST (16 * 1024)
#define SOUND_SEG_BYTES_MIN (8 * 1024)
#define SOUND_SEG_BYTES_MAX (192 * 1024)    /* ~4 s even at 320 kb/s, with headroom */
_Static_assert(SOUND_SEG_BYTES_MIN > MUSE_CHAT_MP3_HOLD, "every fetch must add to what the decoder holds back");

typedef struct {
    noise_ctrl_session_generation_t generation;
    uint32_t session;   /* noise_ctrl_session_live() when it was asked */
    unsigned owner;     /* muse_voice_owner() then */
    uint32_t drops;     /* muse_voice_clip_drops() then */
    int64_t asked_us;
    char path[SOUND_PATH_MAX + 1];
    char request_id[];
} job_t;

/* The reply to the one GET in flight, written on the session task. Frames of
 * an earlier request carry an older generation and are dropped. */
static struct {
    SemaphoreHandle_t lock;
    uint32_t gen;
    uint8_t *buf;
    size_t cap, len;
    int status;
    bool done, complete, too_large;
    face_head_t head;   /* its Content-Range */
} s_rx;

typedef struct {
    size_t len;
    int status;
    bool complete, too_large, not_sent, timed_out;
    bool sized, start_ok;   /* Content-Range gave the file's size, and the range's start */
    uint32_t total, start, end, content_length;
    bool have_length;
    char etag[FACE_ETAG_MAX];   /* strong only */
} reply_t;

static atomic_bool s_busy;   /* a job is s_job's or the worker's */
static TaskHandle_t s_worker;
static job_t *volatile s_job;

#define MSG_MUTED "the gadget's speaker is off, at volume 0 or quiet face down: ask the user to turn it up"
#define MSG_UNSUPPORTED "this gadget's speaker isn't available"
#define MSG_STALE "the gadget's connection changed: nothing was played"
#define MSG_TOO_LARGE "the MP3 is over 16 MB: make it shorter or lower its bitrate"
#define MSG_BUSY "another sound is playing or waiting to play: try again when it ends"
#define MSG_CHANGED "the file changed during the download: try again"
#define MSG_OTHER_PART "the VM sent another part of the file than was asked for"

/* Why a sound wasn't queued, apart from its JSON, which can fail to allocate. Only the message reaches Muse, so it
 * starts with the code. */
typedef struct {
    const char *code;
    char message[192];
} outcome_t;

static void vfail(outcome_t *o, const char *code, const char *fmt, va_list ap)
{
    int n = snprintf(o->message, sizeof(o->message), "%s: ", code);
    vsnprintf(o->message + n, sizeof(o->message) - n, fmt, ap);
    o->code = code;
}

static bool fail(outcome_t *o, const char *code, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vfail(o, code, fmt, ap);
    va_end(ap);
    return false;
}

static cJSON *failure_json(const outcome_t *o)
{
    cJSON *result = cJSON_CreateObject();
    cJSON *error = NULL;
    if (!cJSON_AddBoolToObject(result, "ok", false) || !(error = cJSON_AddObjectToObject(result, "error")) ||
        !cJSON_AddStringToObject(error, "code", o->code) ||
        !cJSON_AddStringToObject(error, "message", o->message)) {
        cJSON_Delete(result);   /* no answer beats one without its ok or its message */
        return NULL;
    }
    return result;
}

static cJSON *error_result(const char *code, const char *fmt, ...)
{
    outcome_t o;
    va_list ap;
    va_start(ap, fmt);
    vfail(&o, code, fmt, ap);
    va_end(ap);
    return failure_json(&o);
}

/* NULL if path names a file on the VM, else why not. */
static const char *path_problem(const char *path)
{
    if (!path) {
        return "path is required: the MP3's path on this VM, e.g. workspace/chime.mp3";
    }
    if (strlen(path) > SOUND_PATH_MAX) {
        return "path is too long: 255 characters at most";
    }
    for (const unsigned char *c = (const unsigned char *)path; *c; c++) {
        if (*c < 0x20 || *c == 0x7f) {
            return "path has a control character";
        }
    }
    const char *at = path + strspn(path, "/");
    if (!*at) {
        return "path names no file: e.g. workspace/chime.mp3";
    }
    while (*at) {
        size_t n = strcspn(at, "/");
        if (n == 2 && at[0] == '.' && at[1] == '.') {
            return "path must not have a .. segment";
        }
        at += n;
        at += strspn(at, "/");
    }
    return NULL;
}

static bool session_is(uint32_t session)
{
    return noise_ctrl_session_live() == session;
}

static bool session_current(const job_t *job)
{
    return session_is(job->session);
}

static void on_frame(void *ctx, int status, const uint8_t *data, size_t len, bool end)
{
    xSemaphoreTake(s_rx.lock, portMAX_DELAY);
    if ((uint32_t)(uintptr_t)ctx == s_rx.gen && !s_rx.done) {
        if (status) s_rx.status = status;
        bool ok = true;
        /* Only a 206's body is the range, or a 200's the whole file. */
        if (len && (s_rx.status == 200 || s_rx.status == 206)) {
            if (len > s_rx.cap - s_rx.len) {
                s_rx.too_large = true;
                ok = false;
            } else {
                memcpy(s_rx.buf + s_rx.len, data, len);
                s_rx.len += len;
            }
        }
        s_rx.complete = end && status >= 0 && ok;
        s_rx.done = end || status < 0 || !ok;
    }
    xSemaphoreGive(s_rx.lock);
}

static void on_header(void *ctx, const char *name, size_t name_len, const char *value, size_t value_len)
{
    xSemaphoreTake(s_rx.lock, portMAX_DELAY);
    if ((uint32_t)(uintptr_t)ctx == s_rx.gen && !s_rx.done) {
        face_head_header(&s_rx.head, name, name_len, value, value_len);
    }
    xSemaphoreGive(s_rx.lock);
}

static bool rx_done(void)
{
    xSemaphoreTake(s_rx.lock, portMAX_DELAY);
    bool done = s_rx.done;
    xSemaphoreGive(s_rx.lock);
    return done;
}

/* GETs [off, off + want) of url into buf on the job's session alone, and waits for the whole reply or the
 * deadline. No If-Range: a miss would send the whole new file, in a frame that can be larger than the session
 * takes, which ends it. */
static void get_range(const job_t *job, const char *url, size_t off, uint8_t *buf, size_t want, int64_t deadline_us,
                      reply_t *out)
{
    memset(out, 0, sizeof(*out));
    char range[48];
    snprintf(range, sizeof(range), "bytes=%u-%u", (unsigned)off, (unsigned)(off + want - 1));
    const char *headers[] = { "Range", range, NULL };
    xSemaphoreTake(s_rx.lock, portMAX_DELAY);
    uint32_t token = ++s_rx.gen;
    s_rx.buf = buf;
    s_rx.cap = want;
    s_rx.len = 0;
    s_rx.status = 0;
    s_rx.done = s_rx.complete = s_rx.too_large = false;
    face_head_reset(&s_rx.head);
    xSemaphoreGive(s_rx.lock);

    int64_t id = noise_ctrl_req_open_bound_hdr(job->session, false, "GET", url, headers, true, on_frame, on_header,
                                               (void *)(uintptr_t)token);
    while (id && !rx_done() && session_current(job)) {
        if (esp_timer_get_time() >= deadline_us) {
            out->timed_out = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(SOUND_POLL_MS));
    }

    xSemaphoreTake(s_rx.lock, portMAX_DELAY);
    s_rx.gen++;   /* drop anything still to come for this request */
    s_rx.buf = NULL;
    out->len = s_rx.len;
    out->status = s_rx.status;
    out->complete = s_rx.complete;
    out->too_large = s_rx.too_large;
    out->sized = s_rx.head.have_total;
    out->total = s_rx.head.total;
    out->start_ok = s_rx.head.range_start_ok;
    out->start = s_rx.head.range_start;
    out->end = s_rx.head.range_end;
    out->content_length = s_rx.head.content_length;
    out->have_length = s_rx.head.have_length;
    snprintf(out->etag, sizeof(out->etag), "%s", s_rx.head.etag);
    xSemaphoreGive(s_rx.lock);
    out->not_sent = !id;
    if (id && !out->complete) noise_ctrl_req_cancel(id);
}

/* True streaming: the file is fetched segment by segment (Range requests no
 * larger than a reply frame), each segment decoded and queued while the
 * previous plays, so neither the whole MP3 nor whole PCM (600 s of it) is
 * ever resident. Peak is one segment of MP3 (<=192 KB) plus two segment PCMs
 * (6 s, 192 KB at most each) plus the decoder workspace. One decoder runs
 * through the whole file: what a decode leaves (a frame cut by the
 * segment's end, its next header, the part past 6 s) goes first in the next
 * one, its bit reservoir with it, so the segments play as the file would
 * whole. The rest of a large ID3v2 tag (cover art) is skipped by Range.
 *
 * The first range's Content-Range gives the file's size, which every later
 * range must name, and its ETag, when it had one, which every later reply
 * must name too: a file replaced mid-stream is never spliced. Without
 * Content-Range the end is found by a short/empty reply or a 416, and the
 * 16 MB cap by a one-byte probe past it. Errors before the first segment
 * queues answer as failures with nothing played; after it, the answer is
 * already sent and the stream just stops early. */
typedef struct {
    const job_t *job;
    const char *url;
    size_t off;          /* bytes fetched so far */
    bool sized;
    uint32_t total;
    char etag[FACE_ETAG_MAX];
    bool eof;
} stream_t;

/* Fetches up to want bytes at the stream's offset into buf, range by range.
 * *got is the segment's length (short only at EOF). */
static bool fetch_segment(stream_t *s, uint8_t *buf, size_t want, bool first, size_t *got, outcome_t *o)
{
    size_t chunk = noise_ctrl_req_max_body();
    int64_t deadline = first ? s->job->asked_us + SOUND_TIMEOUT_US : esp_timer_get_time() + SOUND_SEGMENT_US;
    *got = 0;
    while (*got < want && !s->eof) {
        if (!session_current(s->job)) {
            return fail(o, "session_changed", MSG_STALE);
        }
        size_t room = SOUND_MAX_BYTES - s->off;
        uint8_t probe;
        size_t sub = want - *got;
        if (sub > chunk) {
            sub = chunk;
        }
        if (!room) {
            sub = 1;   /* one byte past the cap: there is none, or it's too large */
        } else if (sub > room) {
            sub = room;
        }
        reply_t r;
        get_range(s->job, s->url, s->off, room ? buf + *got : &probe, sub, deadline, &r);
        if (!session_current(s->job)) {
            return fail(o, "session_changed", MSG_STALE);
        }
        if (r.not_sent) {
            return fail(o, "download_failed", "couldn't send the request to the VM");
        }
        if (r.timed_out) {
            return fail(o, "download_failed", "the download timed out");
        }
        if (s->off && s->etag[0] && r.etag[0] && strcmp(r.etag, s->etag)) {
            return fail(o, "download_failed", MSG_CHANGED);   /* another file's answer, whatever its status */
        }
        if (!room && (r.too_large || (r.complete && r.len))) {
            return fail(o, "too_large", MSG_TOO_LARGE);
        }
        if (r.too_large) {
            return fail(o, "download_failed", "the VM ignored Range and sent more than was asked for");
        }
        if (!r.complete) {
            return fail(o, "download_failed", r.status == NOISE_CTRL_REQ_TOO_LARGE
                                                  ? "the VM sent a frame too large for this gadget"
                                                  : "the connection to the VM dropped");
        }
        if (r.status == 416) {
            if ((s->sized && s->total != s->off) || (r.sized && r.total != s->off)) {
                return fail(o, "download_failed", MSG_CHANGED);
            }
            s->eof = true;   /* starts at the end: an empty file, or the last range was full */
            break;
        }
        if (r.status == 404) {
            return fail(o, "not_found", "no such file on this VM: check the path");
        }
        if (r.status != 206 && !(r.status == 200 && s->off == 0)) {
            return fail(o, "download_failed", "the VM answered HTTP %d", r.status);
        }
        if (!s->etag[0]) {
            snprintf(s->etag, sizeof(s->etag), "%s", r.etag);
        } else if (strcmp(r.etag, s->etag)) {
            return fail(o, "download_failed", MSG_CHANGED);
        }
        if (r.status == 206 && (s->sized || r.sized)) {
            if (s->sized && r.sized && r.total != s->total) {
                return fail(o, "download_failed", MSG_CHANGED);
            }
            if (!r.sized || !r.start_ok || r.start != s->off || r.total < s->off) {
                return fail(o, "download_failed", MSG_OTHER_PART);
            }
            s->sized = true;
            s->total = r.total;
            if (s->total > SOUND_MAX_BYTES) {
                return fail(o, "too_large", MSG_TOO_LARGE);
            }
            if (r.len != (s->total - s->off < sub ? s->total - s->off : sub) || !r.len ||
                r.end != s->off + r.len - 1) {
                return fail(o, "download_failed", MSG_OTHER_PART);
            }
        }
        if (r.status == 200 && r.have_length && r.content_length != r.len) {
            return fail(o, "download_failed", MSG_OTHER_PART);
        }
        if (!room) {
            s->eof = true;   /* the byte past the cap: none */
            break;
        }
        s->off += r.len;
        *got += r.len;
        if (r.status == 200 || !r.len || (s->sized && s->off == s->total)) {
            s->eof = true;
        }
    }
    return true;
}

static bool queue_clip(const job_t *job, int16_t **pcm, size_t frames, outcome_t *o, bool first)
{
    if (first && esp_timer_get_time() - job->asked_us > SOUND_ANSWER_US) {
        return fail(o, "timed_out", "the sound took too long to get ready: nothing was played");
    }
    switch (muse_voice_request_clip(*pcm, frames, job->owner, job->drops, session_is, job->session)) {
    case MUSE_VOICE_CLIP_QUEUED:
        *pcm = NULL;
        return true;
    case MUSE_VOICE_CLIP_FENCED:
        return fail(o, "session_changed", MSG_STALE);
    case MUSE_VOICE_CLIP_BUSY:
        return fail(o, "busy", MSG_BUSY);
    case MUSE_VOICE_CLIP_MUTED:
        return fail(o, "muted", MSG_MUTED);
    case MUSE_VOICE_CLIP_STALE:
        return fail(o, "owner_changed", "the gadget changed hands: nothing was played");
    case MUSE_VOICE_CLIP_DROPPED:
        return fail(o, "interrupted", "a talk press, a call or a mute came while it got ready: nothing was played");
    default:
        return fail(o, "unsupported", MSG_UNSUPPORTED);
    }
}

/* The answer to a sound that will play, made before it's queued: without one Muse would wait it out (and might ask
 * again) while it plays. NULL if it couldn't be made. */
static cJSON *queued_json(size_t len, int duration_ms, bool truncated)
{
    cJSON *result = cJSON_CreateObject();
    cJSON *payload = NULL;
    if (!cJSON_AddBoolToObject(result, "ok", true) || !(payload = cJSON_AddObjectToObject(result, "payload")) ||
        !cJSON_AddBoolToObject(payload, "queued", true) || !cJSON_AddNumberToObject(payload, "duration_ms", duration_ms) ||
        !cJSON_AddBoolToObject(payload, "truncated", truncated) || !cJSON_AddNumberToObject(payload, "bytes", (double)len)) {
        cJSON_Delete(result);
        return NULL;
    }
    return result;
}

/* An avatar clip steps aside only when its memory makes a stage fit; the yield
 * then holds until the stream ends (avatar_back, once), so playback can't
 * restart under the next segment's buffers. */
static void avatar_aside(bool *aside, size_t need)
{
#if CONFIG_MUSE_AVATAR_ANIMATIONS
    if (!*aside && muse_avatar_motion_frees(need)) {
        muse_avatar_motion_yield(true);
        *aside = true;
    }
    if (*aside && heap_caps_get_free_size(MALLOC_CAP_SPIRAM) < need) {
        muse_avatar_motion_drop_frame();
    }
#else
    (void)aside;
    (void)need;
#endif
}

static void avatar_back(bool aside)
{
#if CONFIG_MUSE_AVATAR_ANIMATIONS
    if (aside) {
        muse_avatar_motion_yield(false);
    }
#else
    (void)aside;
#endif
}

/* The next segment's bytes: about 4 s at the rate the last decode measured. The arguments are 32-bit, as size_t
 * is on the chip: audio * 64000 passes 2^32 from 67 KB, so the product is 64-bit. */
static size_t next_segment_bytes(uint32_t audio, uint32_t frames)
{
    uint64_t want = (uint64_t)audio * SOUND_SEG_FRAMES / frames;
    return want < SOUND_SEG_BYTES_MIN ? SOUND_SEG_BYTES_MIN
         : want > SOUND_SEG_BYTES_MAX ? SOUND_SEG_BYTES_MAX : (size_t)want;
}

/* The sound's length from its first decode: what that gave, and the rest of the file at the rate it measured.
 * 64-bit: rest * frames passes 2^32 for a file of 1 MB. */
static uint64_t estimated_frames(uint32_t frames, uint32_t rest, uint32_t audio)
{
    return frames + (uint64_t)rest * frames / audio;
}

/* 64-bit: frames * 1000 passes 2^32 past 268 s. */
static int frames_ms(uint32_t frames)
{
    return (int)((uint64_t)frames * 1000 / SOUND_RATE);
}

/* Whether any of the sound is still to fetch or decode. */
static bool stream_more(const stream_t *s, size_t have, bool junk, size_t total_frames)
{
    return !junk && (!s->eof || have) && total_frames < SOUND_MAX_FRAMES;
}

static void run(job_t *job)
{
    int64_t t0 = esp_timer_get_time();
    outcome_t o = { 0 };
    bool aside = false, busy = true;   /* s_busy is this job's until released, once */
    char *url = vm_file_request_path(job->path);
    muse_chat_mp3_stream_t *dec = url ? muse_chat_mp3_stream_new() : NULL;
    bool ok = dec != NULL;
    if (!ok) {
        fail(&o, "out_of_memory", "the gadget couldn't allocate the download");
    }
    stream_t s = { .job = job, .url = url };
    size_t total_frames = 0, seg_bytes = SOUND_SEG_BYTES_FIRST, seg_cap = 0;
    size_t have = 0;   /* bytes at seg the decoder hasn't used: they go first in its next call */
    uint8_t *seg = NULL;
    bool answered = false, truncated = false, junk = false;
    int first_fetch_ms = -1;
    while (ok && stream_more(&s, have, junk, total_frames)) {
        if (!s.eof && have < seg_bytes) {
            if (seg_bytes > seg_cap) {
                avatar_aside(&aside, seg_bytes + SOUND_SEG_CAP * sizeof(int16_t) + SOUND_DECODE_WORKSPACE);
                uint8_t *fit = heap_caps_realloc(seg, seg_bytes, MALLOC_CAP_SPIRAM);   /* keeps what's held */
                if (!fit) {
                    ESP_LOGW(TAG, "segment buffer: no %u B PSRAM block (free %u, largest %u)", (unsigned)seg_bytes,
                             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
                             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
                    ok = fail(&o, "out_of_memory", "the gadget couldn't allocate the download");
                    break;
                }
                seg = fit;
                seg_cap = seg_bytes;
            }
            size_t got = 0;
            ok = fetch_segment(&s, seg + have, seg_bytes - have, !answered, &got, &o);
            if (!ok) {
                break;
            }
            have += got;
            if (first_fetch_ms < 0) {
                first_fetch_ms = (int)((esp_timer_get_time() - t0) / 1000);
            }
            if (!have) {
                continue;   /* the end, with nothing held */
            }
        }
        int16_t *pcm = NULL;
        muse_chat_mp3_progress_t p;
        avatar_aside(&aside, SOUND_SEG_CAP * sizeof(int16_t) + SOUND_DECODE_WORKSPACE);
        size_t frames = muse_chat_mp3_stream_decode(dec, seg, have, s.eof, SOUND_SEG_CAP, &pcm, &p,
                                                    esp_timer_get_time() + SOUND_DECODE_US);
        if (!pcm) {
            ok = fail(&o, "out_of_memory", "the gadget couldn't allocate the sound");
            break;
        }
        memmove(seg, seg + p.used, have - p.used);
        have -= p.used;
        junk = p.junk;
        if (junk) {
            truncated = true;   /* the rest isn't MP3 */
        }
        if (p.skip && s.sized && !have) {
            /* The rest of an ID3v2 tag (cover art, say): skipped by Range, never fetched. */
            size_t jump = p.skip < s.total - s.off ? p.skip : s.total - s.off;
            muse_chat_mp3_stream_skipped(dec, jump);
            s.off += jump;
            s.eof = s.off == s.total;
        }
        if (!frames) {
            free(pcm);
            if (!p.used && (s.eof || have >= seg_bytes)) {
                break;   /* nothing more of it decodes */
            }
            continue;
        }
        seg_bytes = next_segment_bytes((uint32_t)p.audio, (uint32_t)frames);
        if (total_frames + frames > SOUND_MAX_FRAMES) {
            frames = SOUND_MAX_FRAMES - total_frames;
            truncated = true;
        }
        /* Wait for the previous segment to finish (fetched and decoded meanwhile), however long it waits: the
         * voice task holds a queued clip through a reply or an established call (muse_voice_request_clip) and
         * plays it after. It ends the wait itself: a stop for good (a press, a call starting, a mute, a failed
         * write) moves the drop count, which then refuses this one; a session or owner change frees the slot,
         * and the fence or owner refuses it. */
        while (answered && muse_voice_clip_pending() && muse_voice_clip_drops() == job->drops) {
            vTaskDelay(pdMS_TO_TICKS(SOUND_POLL_MS));
        }
        bool first = !answered;
        cJSON *answer = NULL;
        size_t answer_bytes = 0;
        int answer_ms = 0;
        if (first) {
            /* Estimate from the first decode's measured rate and the size
             * Content-Range named; without a size, only what's decoded.
             * The answer is made before queueing: a sound is never queued
             * without its answer. */
            answer_bytes = s.sized ? s.total : s.off;
            uint64_t est = s.sized ? estimated_frames((uint32_t)frames, (uint32_t)(s.total - (s.off - have)),
                                                      (uint32_t)p.audio)
                                   : frames;
            if (est > SOUND_MAX_FRAMES) {
                est = SOUND_MAX_FRAMES;
                truncated = true;
            }
            answer_ms = frames_ms((uint32_t)est);
            answer = queued_json(answer_bytes, answer_ms, truncated);
            if (!answer) {
                free(pcm);
                ok = fail(&o, "out_of_memory", "the gadget couldn't allocate the answer: nothing was played");
                break;
            }
        }
        if (!queue_clip(job, &pcm, frames, &o, first)) {
            cJSON_Delete(answer);
            free(pcm);
            ok = false;
            break;
        }
        total_frames += frames;
        if (first) {
            ESP_LOGI(TAG, "queued (streaming): %u bytes of MP3 -> ~%d ms of sound (first fetch %d ms)",
                     (unsigned)answer_bytes, answer_ms, first_fetch_ms);
            /* Answer now; s_busy stays held until the last segment queues,
             * so a second sound is refused busy instead of overlapping.
             * A sound with nothing left to fetch or decode is done: free it
             * first, so Muse may ask again the moment it has the answer. */
            if (!stream_more(&s, have, junk, total_frames)) {
                atomic_store(&s_busy, false);
                busy = false;
            }
            noise_ctrl_send_command_result(job->generation, job->request_id, answer);
            answered = true;
        }
    }
    free(seg);
    free(url);
    muse_chat_mp3_stream_free(dec);
    avatar_back(aside);
    if (!answered && ok && !total_frames) {
        ok = s.off == 0 ? fail(&o, "empty", "the file is empty")
                        : fail(&o, "not_mp3", "it couldn't be decoded as MP3: save an MP3 file at 11 kHz or more");
    }
    if (!answered) {
        ESP_LOGW(TAG, "not played: %s (%u bytes fetched)", o.code, (unsigned)s.off);
    } else {
        ESP_LOGI(TAG, "streamed: %u frames in segments%s%s", (unsigned)total_frames, ok ? "" : ", stopped early: ",
                 ok ? "" : o.code);
    }
    if (busy) {
        atomic_store(&s_busy, false);
    }
    if (!answered) {
        noise_ctrl_send_command_result(job->generation, job->request_id, failure_json(&o));
    }
    free(job);
}

/* One task for every sound, never deleted: deleting a task made with caps can need internal RAM, and abort
 * without it. */
static void worker(void *arg)
{
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        job_t *job = s_job;
        s_job = NULL;
        if (job) run(job);
    }
}

cJSON *sound_play_command(cJSON *params, const char *request_id,
                          noise_ctrl_session_generation_t session_generation)
{
    const char *path = cJSON_GetStringValue(cJSON_GetObjectItem(params, "path"));
    const char *problem = path_problem(path);
    if (problem) {
        return error_result("bad_params", "%s", problem);
    }
    if (!muse_voice_clip_supported()) {
        return error_result("unsupported", MSG_UNSUPPORTED);
    }
    if (muse_voice_clip_muted()) {
        return error_result("muted", MSG_MUTED);
    }
    uint32_t session = noise_ctrl_session_live();
    if (!session) {
        return error_result("session_changed", MSG_STALE);
    }
    bool idle = false;
    if (!atomic_compare_exchange_strong(&s_busy, &idle, true)) {
        return error_result("busy", "a sound is still downloading: try again in a moment");
    }
    /* Under the reservation: a download that queues its sound and frees the worker can't slip in between, and
     * none starts while a sound waits or plays (its download would hold a second sound's PSRAM). */
    if (muse_voice_clip_pending()) {
        atomic_store(&s_busy, false);
        return error_result("busy", MSG_BUSY);
    }
    /* Its stack in PSRAM: the task writes no flash, and internal RAM is the Noise session's. */
    if (!s_worker && xTaskCreateWithCaps(worker, "sound_play", SOUND_TASK_STACK, NULL, 4, &s_worker,
                                         MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        s_worker = NULL;
        atomic_store(&s_busy, false);
        return error_result("out_of_memory", "the gadget couldn't start the download");
    }
    if (!request_id) request_id = "";
    if (!s_rx.lock) s_rx.lock = xSemaphoreCreateMutex();
    job_t *job = s_rx.lock ? calloc(1, sizeof(*job) + strlen(request_id) + 1) : NULL;
    if (!job) {
        atomic_store(&s_busy, false);
        return error_result("out_of_memory", "the gadget couldn't allocate the download");
    }
    job->generation = session_generation;
    job->session = session;
    job->owner = muse_voice_owner();
    job->drops = muse_voice_clip_drops();   /* a press, a call or a mute from here on refuses it */
    job->asked_us = esp_timer_get_time();
    strcpy(job->path, path);
    strcpy(job->request_id, request_id);
    /* Before the worker has it: once it does, its result follows, and a failed answer here would be a second. */
    cJSON *async = cJSON_CreateObject();
    if (!cJSON_AddBoolToObject(async, "_async", true)) {
        cJSON_Delete(async);
        free(job);
        atomic_store(&s_busy, false);
        return error_result("out_of_memory", "the gadget couldn't start the download");
    }
    s_job = job;
    xTaskNotifyGive(s_worker);
    ESP_LOGI(TAG, "sound.play: %u-character path", (unsigned)strlen(path));
    return async;
}

#endif /* CONFIG_MUSE_SOUND_PLAY */
