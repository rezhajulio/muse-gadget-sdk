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

/*
 * Ed25519 verification only (RFC 8032), for dual-boot OTA manifest
 * signatures. The bundled TF-PSA-Crypto has no EdDSA, so this is a
 * small self-contained verifier: 5x51-bit field arithmetic, extended
 * twisted-Edwards coordinates, cofactorless equation [S]B = R + [H]A
 * with S < L enforced. Every input is public (key, signature,
 * manifest), so it is deliberately not constant-time and must never
 * be used with secret data. Signing happens only in CI
 * (tools/ed25519_sign.py); there is no private-key code here.
 *
 * SHA-512 is supplied by the caller (PSA on device, OpenSSL in host
 * tests) so this file stays dependency-free and host-testable.
 */
typedef void (*muse_sha512_fn)(void *ctx, const uint8_t *data, size_t len,
                               uint8_t out[64]);

/* msg is the canonical manifest string; capped at 960 bytes. */
bool muse_ed25519_verify(const uint8_t pubkey[32], const uint8_t sig[64],
                         const uint8_t *msg, size_t msg_len,
                         muse_sha512_fn sha512, void *sha512_ctx);

#ifdef __cplusplus
}
#endif
