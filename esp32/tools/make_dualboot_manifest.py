#!/usr/bin/env python3
# Copyright (c) 2026 Rezha Julio
# SPDX-License-Identifier: Apache-2.0
"""Write the dual-boot OTA release manifest.json (OTA design section 3).

CI (dev-build.yml) runs this over the published app .bin so a device can
verify a staged download by size + SHA-256 and check project/slot/table
before the neighbour firmware writes it. When OTA_SIGNING_KEY is in the
environment (Actions secret: base64 Ed25519 seed or PEM), the manifest
is signed (phase 4, tools/ed25519_sign.py); without it signature stays
null and devices accept it with a log line, as designed.

--compat-out also writes an unsigned copy: pre-signing CrossPlay builds
reject a non-null signature outright, so manifest.json stays unsigned
for them while current firmware fetches manifest-signed.json.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import ed25519_sign


def manifest(bin_path: pathlib.Path, commit: str, built_at: str) -> dict:
    data = bin_path.read_bytes()
    return {
        "schema": 1,
        "project": "muse-gadget",
        "repo": "rezhajulio/muse-gadget-sdk",
        "branch": "dev",
        "commit": commit,
        "short": commit[:7],
        "built_at": built_at,
        "asset": bin_path.name,
        "size": len(data),
        "sha256": hashlib.sha256(data).hexdigest(),
        "slot": "app1",
        "min_table": "v3",
        "signature": None,
    }


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("bin", type=pathlib.Path, help="published app .bin asset")
    ap.add_argument("--commit", required=True, help="full commit SHA")
    ap.add_argument("--built-at", required=True, help="UTC build time, ISO 8601 Z")
    ap.add_argument("--out", type=pathlib.Path, required=True)
    ap.add_argument("--compat-out", type=pathlib.Path, default=None,
                    help="also write an unsigned copy for pre-signing firmware")
    args = ap.parse_args()
    if len(args.commit) != 40 or any(c not in "0123456789abcdef" for c in args.commit):
        ap.error("--commit must be a full lowercase SHA")
    m = manifest(args.bin, args.commit, args.built_at)
    secret = os.environ.get("OTA_SIGNING_KEY", "").strip()
    if secret:
        m = ed25519_sign.sign_manifest_checked(m, secret)
        if m["signature"]:
            print("manifest signed (Ed25519)", file=sys.stderr)
        else:
            # Secret does not match the pubkey embedded in the
            # firmwares: publish unsigned (allow + log on device)
            # rather than signed-invalid (refused on device).
            print("WARNING: OTA_SIGNING_KEY does not match embedded "
                  "pubkey; manifest unsigned", file=sys.stderr)
    else:
        print("OTA_SIGNING_KEY not set; manifest unsigned", file=sys.stderr)
    args.out.write_text(json.dumps(m, indent=2) + "\n")
    if args.compat_out:
        compat = dict(m, signature=None)
        args.compat_out.write_text(json.dumps(compat, indent=2) + "\n")


if __name__ == "__main__":
    main()
