/*
 * Copyright (c) 2026 Rezha Julio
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

#include "muse_exfat.h"

#include <string.h>

#define SECTOR 512
#define CLUSTER_END 0xFFFFFFF8u
#define CLUSTER_BAD 0xFFFFFFF7u

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t rd32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint64_t rd64(const uint8_t *p) { return (uint64_t)rd32(p) | ((uint64_t)rd32(p + 4) << 32); }

static bool read_sector(muse_exfat_t *fs, uint64_t lba, uint8_t *dst)
{
    return fs->read(fs->ctx, lba, 1, dst);
}

/* Locate the exFAT partition: superfloppy, MBR, or GPT. Returns the
 * partition start LBA, or UINT64_MAX. `sec` holds sector 0 on entry. */
static uint64_t find_partition(muse_exfat_t *fs, const uint8_t *sec)
{
    if (memcmp(sec + 3, "EXFAT   ", 8) == 0) return 0;
    if (sec[510] != 0x55 || sec[511] != 0xAA) return UINT64_MAX;
    for (int i = 0; i < 4; i++) {
        const uint8_t *e = sec + 446 + i * 16;
        if (e[4] == 0xEE) {
            /* Protective MBR: GPT header at LBA 1. */
            uint8_t gpt[SECTOR];
            if (!read_sector(fs, 1, gpt) || memcmp(gpt, "EFI PART", 8) != 0) return UINT64_MAX;
            uint64_t entries_lba = rd64(gpt + 72);
            uint32_t count = rd32(gpt + 80);
            uint32_t entry_size = rd32(gpt + 84);
            if (entry_size < 128 || entry_size > SECTOR || count > 1024) return UINT64_MAX;
            /* Microsoft Basic Data GUID: EBD0A0A2-B9E5-4433-87C0-68B6B72699C7,
             * stored little-endian per field. Take the first such entry;
             * fall back to the first non-empty entry. */
            static const uint8_t basic_data[16] = {0xA2, 0xA0, 0xD0, 0xEB, 0xE5, 0xB9, 0x33, 0x44,
                                                   0x87, 0xC0, 0x68, 0xB6, 0xB7, 0x26, 0x99, 0xC7};
            uint64_t first = UINT64_MAX;
            uint32_t per_sector = SECTOR / entry_size;
            for (uint32_t i = 0; i < count; i++) {
                uint8_t buf[SECTOR];
                if (!read_sector(fs, entries_lba + i / per_sector, buf)) return UINT64_MAX;
                const uint8_t *en = buf + (i % per_sector) * entry_size;
                bool empty = true;
                for (int b = 0; b < 16; b++) empty &= en[b] == 0;
                if (empty) continue;
                if (first == UINT64_MAX) first = rd64(en + 32);
                if (memcmp(en, basic_data, 16) == 0) return rd64(en + 32);
            }
            return first;
        }
        if (e[4] == 0x07 || e[4] == 0x0B || e[4] == 0x0C) {
            uint32_t lba = rd32(e + 8);
            if (lba) return lba;
        }
    }
    return UINT64_MAX;
}

bool muse_exfat_open(muse_exfat_t *fs, muse_exfat_read_fn read, void *ctx)
{
    memset(fs, 0, sizeof(*fs));
    fs->read = read;
    fs->ctx = ctx;
    uint8_t sec[SECTOR];
    if (!read_sector(fs, 0, sec)) return false;
    uint64_t part = find_partition(fs, sec);
    if (part == UINT64_MAX) return false;
    if (part && !read_sector(fs, part, sec)) return false;
    if (memcmp(sec + 3, "EXFAT   ", 8) != 0) return false;
    if (sec[108] != 9) return false;   /* 512-byte sectors only */
    uint32_t spc_shift = sec[109];
    if (spc_shift > 12) return false;  /* cluster at most 2 MiB */
    fs->part_lba = part;
    fs->volume_sectors = rd64(sec + 72);
    fs->fat_lba = rd32(sec + 80);
    fs->heap_lba = rd32(sec + 88);
    fs->cluster_count = rd32(sec + 92);
    fs->root_cluster = rd32(sec + 96);
    fs->sectors_per_cluster = 1u << spc_shift;
    if (!fs->volume_sectors || !fs->cluster_count || fs->root_cluster < 2 ||
        fs->root_cluster >= fs->cluster_count + 2 ||
        fs->heap_lba >= fs->volume_sectors || fs->fat_lba >= fs->heap_lba) {
        return false;
    }
    return true;
}

static uint64_t cluster_lba(const muse_exfat_t *fs, uint32_t cluster)
{
    return fs->part_lba + fs->heap_lba + (uint64_t)(cluster - 2) * fs->sectors_per_cluster;
}

static bool fat_next(muse_exfat_t *fs, uint32_t cluster, uint32_t *next)
{
    uint64_t byte = (uint64_t)cluster * 4;
    uint8_t sec[SECTOR];
    if (!read_sector(fs, fs->part_lba + fs->fat_lba + byte / SECTOR, sec)) return false;
    *next = rd32(sec + (byte % SECTOR));
    return true;
}

static bool cluster_ok(const muse_exfat_t *fs, uint32_t cluster)
{
    return cluster >= 2 && cluster < fs->cluster_count + 2;
}

/* Walk a cluster chain, calling visit() per cluster until it returns
 * false (stop, success) or the chain ends. Bounded by cluster_count. */
typedef bool (*cluster_visit_fn)(void *ctx, uint32_t cluster);
static bool walk_chain(muse_exfat_t *fs, uint32_t first, bool contiguous, uint64_t bytes,
                       cluster_visit_fn visit, void *ctx)
{
    uint32_t cluster = first;
    uint64_t cluster_bytes = (uint64_t)fs->sectors_per_cluster * SECTOR;
    uint64_t needed = bytes ? (bytes + cluster_bytes - 1) / cluster_bytes : UINT64_MAX;
    for (uint64_t i = 0; i < needed; i++) {
        if (!cluster_ok(fs, cluster)) return false;
        if (!visit(ctx, cluster)) return true;
        if (i + 1 == needed) break;
        if (contiguous) {
            cluster++;
        } else {
            uint32_t next;
            if (!fat_next(fs, cluster, &next)) return false;
            if (next >= CLUSTER_END) return i + 1 >= needed || bytes == 0;
            if (next == CLUSTER_BAD) return false;
            cluster = next;
        }
        if (i > fs->cluster_count) return false;   /* FAT loop */
    }
    return true;
}

/* ─── Directory search ──────────────────────────────────────────────────── */

typedef struct {
    muse_exfat_t *fs;
    const char *name;
    size_t name_len;
    muse_exfat_file_t *out;
    bool found;
    /* Pending file entry set being assembled. */
    int secondaries_left;
    bool pending_dir;
    bool have_stream;
    muse_exfat_file_t pending;
    char pending_name[256];
    size_t pending_name_len;
    bool pending_name_bad;
} find_ctx_t;

static bool name_matches(const find_ctx_t *c)
{
    if (c->pending_name_bad || c->pending_name_len != c->name_len) return false;
    for (size_t i = 0; i < c->name_len; i++) {
        char a = c->pending_name[i], b = c->name[i];
        if (a >= 'A' && a <= 'Z') a += 'a' - 'A';
        if (b >= 'A' && b <= 'Z') b += 'a' - 'A';
        if (a != b) return false;
    }
    return true;
}

static void find_entry(find_ctx_t *c, const uint8_t *e)
{
    uint8_t type = e[0];
    if (type == 0x85) {   /* file entry: starts a set */
        c->secondaries_left = e[1];
        c->pending_dir = (rd16(e + 4) & 0x10) != 0;
        c->have_stream = false;
        c->pending_name_len = 0;
        c->pending_name_bad = false;
        memset(&c->pending, 0, sizeof(c->pending));
        return;
    }
    if (c->secondaries_left <= 0) return;
    c->secondaries_left--;
    if (type == 0xC0) {   /* stream extension */
        c->have_stream = true;
        c->pending.contiguous = (e[1] & 0x02) != 0;
        c->pending.valid_size = rd64(e + 8);
        c->pending.first_cluster = rd32(e + 20);
        c->pending.size = rd64(e + 24);
        /* Some writers leave DataLength at the allocated length and put
         * the real file length in ValidDataLength. The staged image is
         * only the initialized bytes; never stream past them. */
        if (c->pending.valid_size && c->pending.valid_size < c->pending.size) {
            c->pending.size = c->pending.valid_size;
        }
        c->pending.is_dir = c->pending_dir;
    } else if (type == 0xC1) {   /* file name: 15 UTF-16LE chars */
        for (int i = 0; i < 15; i++) {
            uint16_t ch = rd16(e + 2 + i * 2);
            if (!ch) break;
            if (ch > 0x7E || c->pending_name_len >= sizeof(c->pending_name) - 1) {
                c->pending_name_bad = true;   /* our names are ASCII */
            } else {
                c->pending_name[c->pending_name_len++] = (char)ch;
            }
        }
        c->pending_name[c->pending_name_len] = 0;
    }
    if (c->secondaries_left == 0 && c->have_stream && name_matches(c)) {
        *c->out = c->pending;
        c->found = true;
    }
}

static bool find_visit(void *vctx, uint32_t cluster)
{
    find_ctx_t *c = vctx;
    uint8_t sec[SECTOR];
    uint64_t lba = cluster_lba(c->fs, cluster);
    for (uint32_t s = 0; s < c->fs->sectors_per_cluster && !c->found; s++) {
        if (!read_sector(c->fs, lba + s, sec)) return false;
        for (int i = 0; i < SECTOR / 32; i++) {
            const uint8_t *e = sec + i * 32;
            if (e[0] == 0x00) return false;   /* end of directory */
            if (e[0] & 0x80) find_entry(c, e);   /* in-use entries only */
        }
    }
    return !c->found;
}

bool muse_exfat_find_in(muse_exfat_t *fs, const muse_exfat_file_t *dir, const char *name,
                        muse_exfat_file_t *out)
{
    find_ctx_t c = {.fs = fs, .name = name, .name_len = strlen(name), .out = out};
    if (!walk_chain(fs, dir->first_cluster, dir->contiguous, dir->size, find_visit, &c)) {
        return c.found;
    }
    return c.found;
}

bool muse_exfat_find(muse_exfat_t *fs, uint32_t dir_cluster, const char *name,
                     muse_exfat_file_t *out)
{
    muse_exfat_file_t dir = {.first_cluster = dir_cluster, .size = 0, .contiguous = false};
    return muse_exfat_find_in(fs, &dir, name, out);
}

/* ─── File streaming ────────────────────────────────────────────────────── */

typedef struct {
    muse_exfat_t *fs;
    uint8_t *chunk;
    size_t chunk_cap;
    muse_exfat_sink_fn sink;
    void *sink_ctx;
    uint64_t remaining;
    uint64_t delivered;
    bool error;
} stream_ctx_t;

static bool stream_visit(void *vctx, uint32_t cluster)
{
    stream_ctx_t *c = vctx;
    uint64_t lba = cluster_lba(c->fs, cluster);
    uint32_t sectors_left = c->fs->sectors_per_cluster;
    while (sectors_left && c->remaining) {
        uint32_t want = (uint32_t)(c->chunk_cap / SECTOR);
        if (want > sectors_left) want = sectors_left;
        uint64_t want_bytes = (uint64_t)want * SECTOR;
        if (!c->fs->read(c->fs->ctx, lba, want, c->chunk)) {
            c->error = true;
            return false;
        }
        size_t give = want_bytes > c->remaining ? (size_t)c->remaining : (size_t)want_bytes;
        if (!c->sink(c->sink_ctx, c->chunk, give)) {
            c->error = true;
            return false;
        }
        c->delivered += give;
        c->remaining -= give;
        lba += want;
        sectors_left -= want;
    }
    return c->remaining > 0;
}

int64_t muse_exfat_stream(muse_exfat_t *fs, const muse_exfat_file_t *file,
                          uint8_t *chunk, size_t chunk_cap,
                          muse_exfat_sink_fn sink, void *sink_ctx)
{
    if (chunk_cap < SECTOR || chunk_cap % SECTOR) return -1;
    stream_ctx_t c = {.fs = fs, .chunk = chunk, .chunk_cap = chunk_cap,
                      .sink = sink, .sink_ctx = sink_ctx, .remaining = file->size};
    if (!file->size) return 0;
    if (!walk_chain(fs, file->first_cluster, file->contiguous, file->size, stream_visit, &c) ||
        c.error || c.remaining) {
        return -1;
    }
    return (int64_t)c.delivered;
}

typedef struct {
    uint8_t *dst;
    size_t cap;
    size_t got;
} head_ctx_t;

static bool head_sink(void *vctx, const uint8_t *data, size_t len)
{
    head_ctx_t *c = vctx;
    size_t take = len > c->cap - c->got ? c->cap - c->got : len;
    memcpy(c->dst + c->got, data, take);
    c->got += take;
    /* Always true: read_head caps the stream at `cap` bytes, so filling
     * the buffer exactly is success, not an abort. Returning false here
     * made stream_visit report an error whenever the caller asked for
     * exactly `cap` bytes of a larger file (the 0x70-byte image header),
     * while smaller reads (the manifest) worked. */
    return true;
}

int64_t muse_exfat_read_head(muse_exfat_t *fs, const muse_exfat_file_t *file,
                             uint8_t *dst, size_t cap)
{
    static uint8_t chunk[SECTOR];
    head_ctx_t c = {.dst = dst, .cap = cap};
    muse_exfat_file_t f = *file;
    if (f.size > cap) f.size = cap;
    int64_t n = muse_exfat_stream(fs, &f, chunk, sizeof(chunk), head_sink, &c);
    return n < 0 ? -1 : (int64_t)c.got;
}
