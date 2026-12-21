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

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Minimal read-only exFAT reader for the staged dual-boot update.
 *
 * Why: IDF's FatFs is built with FF_FS_EXFAT=0 (hardcoded in ffconf.h),
 * so esp_vfs_fat_sdspi_mount fails FR_NO_FILESYSTEM on the exFAT cards
 * CrossPlay (SdFat, exFAT-capable) stages updates on -- every SDXC card
 * ships exFAT. The writer only ever needs to READ two files inside
 * .dualboot-ota/ (manifest.json + the staged .bin), so instead of
 * vendoring a full exFAT filesystem with write support pointed at the
 * user's books, this reader walks the boot sector, FAT and directory
 * entries and streams file contents out. It never writes a sector.
 * State/attempts that used to be persisted in the manifest on FAT32
 * cards live in muse_nvs on exFAT cards (muse_dualboot_ota.c).
 *
 * Sector size is fixed at 512 (SD cards; the board rejects others).
 * All offsets are bounds-checked against the volume length; cluster
 * chains are length-capped so a corrupt FAT cannot loop forever. */

/* Read `count` 512-byte sectors at `lba` into `dst`. False on error. */
typedef bool (*muse_exfat_read_fn)(void *ctx, uint64_t lba, uint32_t count, uint8_t *dst);

typedef struct {
    muse_exfat_read_fn read;
    void *ctx;
    uint64_t part_lba;        /* partition start sector (0 = superfloppy) */
    uint64_t volume_sectors;
    uint32_t fat_lba;         /* relative to partition start */
    uint32_t heap_lba;        /* cluster heap, relative to partition */
    uint32_t cluster_count;
    uint32_t root_cluster;
    uint32_t sectors_per_cluster;
} muse_exfat_t;

typedef struct {
    uint32_t first_cluster;
    uint64_t size;        /* DataLength */
    uint64_t valid_size;  /* ValidDataLength; initialized bytes */
    bool contiguous;   /* stream extension NoFatChain flag */
    bool is_dir;
} muse_exfat_file_t;

/* Parse MBR/GPT + exFAT boot sector. False if not exFAT. */
bool muse_exfat_open(muse_exfat_t *fs, muse_exfat_read_fn read, void *ctx);

/* Find `name` (single component, ASCII case-insensitive) in the
 * directory whose first cluster is `dir_cluster` (root: fs->root_cluster;
 * directory chains are followed via FAT -- exFAT dirs are never
 * contiguous-flagged in practice, but the flag is honoured if set by
 * passing the dir's file info through muse_exfat_find_in). */
bool muse_exfat_find(muse_exfat_t *fs, uint32_t dir_cluster, const char *name,
                     muse_exfat_file_t *out);
bool muse_exfat_find_in(muse_exfat_t *fs, const muse_exfat_file_t *dir, const char *name,
                        muse_exfat_file_t *out);

/* Stream a file's contents to `sink` in chunks of at most `chunk_cap`
 * (chunk buffer supplied by caller, chunk_cap a multiple of 512).
 * Returns bytes delivered, or -1 on error / size mismatch. The sink
 * returning false aborts with -1. */
typedef bool (*muse_exfat_sink_fn)(void *ctx, const uint8_t *data, size_t len);
int64_t muse_exfat_stream(muse_exfat_t *fs, const muse_exfat_file_t *file,
                          uint8_t *chunk, size_t chunk_cap,
                          muse_exfat_sink_fn sink, void *sink_ctx);

/* Read up to `cap` bytes from the start of a file (manifest, header). */
int64_t muse_exfat_read_head(muse_exfat_t *fs, const muse_exfat_file_t *file,
                             uint8_t *dst, size_t cap);

#ifdef __cplusplus
}
#endif
