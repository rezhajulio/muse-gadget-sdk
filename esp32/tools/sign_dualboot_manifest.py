#!/usr/bin/env python3
# Copyright (c) 2026 Rezha Julio
# SPDX-License-Identifier: Apache-2.0
"""Sign an existing dual-boot OTA manifest.json in place (phase 4).

Reads OTA_SIGNING_KEY from the environment (base64 Ed25519 seed or
PEM). Shared protocol with CrossPlay: signature is base64 Ed25519 over
"schema|project|repo|branch|commit|short|built_at|asset|size|sha256|slot|min_table".
make_dualboot_manifest.py already signs when the secret is present;
this is for re-signing a manifest produced elsewhere.
"""

from __future__ import annotations

import json
import os
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import ed25519_sign


def main() -> None:
    if len(sys.argv) != 2:
        sys.exit(f"usage: {sys.argv[0]} manifest.json")
    secret = os.environ.get("OTA_SIGNING_KEY", "").strip()
    if not secret:
        sys.exit("OTA_SIGNING_KEY is not set; refusing to leave manifest unsigned")
    path = pathlib.Path(sys.argv[1])
    manifest = json.loads(path.read_text())
    signed = ed25519_sign.sign_manifest_checked(manifest, secret)
    if not signed["signature"]:
        sys.exit("OTA_SIGNING_KEY does not match the embedded pubkey; "
                 "manifest left unsigned")
    path.write_text(json.dumps(signed, indent=2) + "\n")
    print(f"signed {path}")


if __name__ == "__main__":
    main()
