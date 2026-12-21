#!/usr/bin/env python3
# Copyright (c) 2026 Rezha Julio
# SPDX-License-Identifier: Apache-2.0
"""Ed25519 signing for dual-boot OTA manifests (OTA design phase 4).

CI-only: the private key lives in the OTA_SIGNING_KEY Actions secret
(base64 of the 32-byte seed, or a PEM PKCS#8 key). Devices only verify
(components/muse/muse_ed25519.c) against the embedded public key.

Pure stdlib implementation following RFC 8032 section 6, so the
workflow needs no pip installs. Signing a small manifest in CI is the
only use; it is not constant-time and must not sign anything else.
"""

from __future__ import annotations

import base64
import hashlib

_Q = 2**255 - 19
_L = 2**252 + 27742317777372353535851937790883648493
_D = (-121665 * pow(121666, _Q - 2, _Q)) % _Q
_I = pow(2, (_Q - 1) // 4, _Q)


def _xrecover(y: int) -> int:
    xx = (y * y - 1) * pow(_D * y * y + 1, _Q - 2, _Q) % _Q
    x = pow(xx, (_Q + 3) // 8, _Q)
    if (x * x - xx) % _Q != 0:
        x = x * _I % _Q
    if x % 2 != 0:
        x = _Q - x
    return x


_BY = 4 * pow(5, _Q - 2, _Q) % _Q
_B = (_xrecover(_BY), _BY)


def _edwards(p: tuple[int, int], q: tuple[int, int]) -> tuple[int, int]:
    x1, y1 = p
    x2, y2 = q
    denom = pow(1 + _D * x1 * x2 * y1 * y2, _Q - 2, _Q)
    x3 = (x1 * y2 + x2 * y1) * denom % _Q
    denom = pow(1 - _D * x1 * x2 * y1 * y2, _Q - 2, _Q)
    y3 = (y1 * y2 + x1 * x2) * denom % _Q
    return x3, y3


def _scalarmult(p: tuple[int, int], e: int) -> tuple[int, int]:
    if e == 0:
        return 0, 1
    q = _scalarmult(p, e // 2)
    q = _edwards(q, q)
    if e & 1:
        q = _edwards(q, p)
    return q


def _encode_int(y: int) -> bytes:
    return y.to_bytes(32, "little")


def _encode_point(p: tuple[int, int]) -> bytes:
    x, y = p
    bits = [(y >> i) & 1 for i in range(255)] + [x & 1]
    return bytes(sum(bits[i * 8 + j] << j for j in range(8)) for i in range(32))


def _hint(m: bytes) -> int:
    h = hashlib.sha512(m).digest()
    return int.from_bytes(h, "little")


def public_key(seed: bytes) -> bytes:
    if len(seed) != 32:
        raise ValueError("Ed25519 seed must be 32 bytes")
    h = hashlib.sha512(seed).digest()
    a = 2**254 + sum(2**i * ((h[i // 8] >> (i % 8)) & 1) for i in range(3, 254))
    return _encode_point(_scalarmult(_B, a))


def sign(seed: bytes, msg: bytes) -> bytes:
    """RFC 8032 deterministic signature (64 bytes) over msg."""
    if len(seed) != 32:
        raise ValueError("Ed25519 seed must be 32 bytes")
    h = hashlib.sha512(seed).digest()
    a = 2**254 + sum(2**i * ((h[i // 8] >> (i % 8)) & 1) for i in range(3, 254))
    pub = _encode_point(_scalarmult(_B, a))
    r = _hint(h[32:64] + msg) % _L
    r_point = _scalarmult(_B, r)
    s = (r + _hint(_encode_point(r_point) + pub + msg) * a) % _L
    return _encode_point(r_point) + _encode_int(s)


def seed_from_secret(secret: str) -> bytes:
    """OTA_SIGNING_KEY: base64 32-byte seed, or PEM PKCS#8 (seed is the
    trailing 32 bytes of the DER)."""
    secret = secret.strip()
    if "BEGIN" in secret:
        body = "".join(
            line.strip() for line in secret.splitlines()
            if line.strip() and "BEGIN" not in line and "END" not in line)
        der = base64.b64decode(body, validate=True)
        if len(der) < 32:
            raise ValueError("PEM key too short")
        return der[-32:]
    seed = base64.b64decode(secret, validate=True)
    if len(seed) != 32:
        raise ValueError("OTA_SIGNING_KEY must decode to a 32-byte seed")
    return seed


def canonical(manifest: dict) -> bytes:
    """Shared protocol string; must match muse_dbota_canonical() and
    the CrossPlay implementation byte for byte."""
    fields = [
        str(manifest["schema"]), manifest["project"], manifest["repo"],
        manifest["branch"], manifest["commit"], manifest["short"],
        manifest["built_at"], manifest["asset"], str(manifest["size"]),
        manifest["sha256"], manifest["slot"], manifest["min_table"],
    ]
    if any("|" in f or not f for f in fields):
        raise ValueError("manifest field empty or contains '|'")
    return "|".join(fields).encode("utf-8")


def sign_manifest(manifest: dict, secret: str) -> dict:
    """Return a copy with base64 signature filled in."""
    seed = seed_from_secret(secret)
    sig = sign(seed, canonical(manifest))
    return {**manifest, "signature": base64.b64encode(sig).decode("ascii")}


# Embedded in both firmwares (muse_dualboot_ota.c / CrossPlay). CI
# signing checks the secret against this key: a wrong or rotated-out
# secret yields an unsigned manifest (devices allow + log) instead of
# a signed-but-invalid one (devices refuse).
OTA_PUBKEY_HEX = "9b70c7ca3a3b31927e7726c67e7a10c63e67f41af87b3ed516e7c56706df4710"


def _decode_point(data: bytes) -> tuple[int, int]:
    y = int.from_bytes(data, "little") & (2**255 - 1)
    sign = data[31] >> 7
    x = _xrecover(y)
    if x & 1 != sign:
        x = _Q - x
    return x, y


def verify(pub: bytes, sig: bytes, msg: bytes) -> bool:
    if len(pub) != 32 or len(sig) != 64:
        return False
    r_point = _decode_point(sig[:32])
    a_point = _decode_point(pub)
    s = int.from_bytes(sig[32:], "little")
    if s >= _L:
        return False
    k = _hint(sig[:32] + pub + msg) % _L
    return _scalarmult(_B, s) == _edwards(r_point, _scalarmult(a_point, k))


def sign_manifest_checked(manifest: dict, secret: str) -> dict:
    """Sign only if the secret matches the embedded public key;
    otherwise return the manifest unsigned (signature null)."""
    seed = seed_from_secret(secret)
    if public_key(seed).hex() != OTA_PUBKEY_HEX:
        return {**manifest, "signature": None}
    return sign_manifest(manifest, secret)
