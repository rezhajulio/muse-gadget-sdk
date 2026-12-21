#!/usr/bin/env python3
# Copyright (c) 2026 Rezha Julio
# SPDX-License-Identifier: Apache-2.0
"""Write the dual-boot OTA release manifest.json (OTA design section 3).

CI (dev-build.yml) runs this over the published app .bin so a device can
verify a staged download by size + SHA-256 and check project/slot/table
before the neighbour firmware writes it. Signature stays null until the
signing phase; integrity is SHA-256 over TLS from GitHub, as designed.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import pathlib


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
    args = ap.parse_args()
    if len(args.commit) != 40 or any(c not in "0123456789abcdef" for c in args.commit):
        ap.error("--commit must be a full lowercase SHA")
    args.out.write_text(json.dumps(manifest(args.bin, args.commit, args.built_at), indent=2) + "\n")


if __name__ == "__main__":
    main()
