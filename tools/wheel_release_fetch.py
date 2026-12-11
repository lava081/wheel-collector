#!/usr/bin/env python3
"""Download and verify prebuilt `wheel-boot.elf` and `wheel-app-a.elf` from GitHub Releases."""
from __future__ import annotations

import argparse
import hashlib
import json
import pathlib
import sys
import urllib.request

DEFAULT_REPO = "lava081/wheel-collector"
EXPECTED_ASSETS = ("wheel-boot.elf", "wheel-app-a.elf")
USER_AGENT = "wheel-collector-release-fetch/1.0"


def fetch_json(url: str) -> dict:
    req = urllib.request.Request(
        url,
        headers={
            "Accept": "application/vnd.github+json",
            "User-Agent": USER_AGENT,
        },
    )
    with urllib.request.urlopen(req, timeout=20) as resp:
        return json.loads(resp.read().decode("utf-8"))


def download_bytes(url: str) -> bytes:
    req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
    with urllib.request.urlopen(req, timeout=60) as resp:
        return resp.read()


def main() -> int:
    repo_root = pathlib.Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo", default=DEFAULT_REPO, help="GitHub owner/repo")
    parser.add_argument("--tag", help="Specific Release tag (defaults to latest)")
    parser.add_argument(
        "--out-dir",
        type=pathlib.Path,
        default=repo_root / "build/releases",
        help="Base directory for downloaded Release assets",
    )
    args = parser.parse_args()

    api_url = (
        f"https://api.github.com/repos/{args.repo}/releases/tags/{args.tag}"
        if args.tag
        else f"https://api.github.com/repos/{args.repo}/releases/latest"
    )
    rel = fetch_json(api_url)
    tag = rel["tag_name"]
    assets = {a["name"]: a for a in rel.get("assets", [])}
    missing = [name for name in EXPECTED_ASSETS if name not in assets]
    if missing:
        raise SystemExit(f"Release {tag} missing assets: {', '.join(missing)}")

    dest_dir = args.out_dir / tag
    dest_dir.mkdir(parents=True, exist_ok=True)

    for name in EXPECTED_ASSETS:
        meta = assets[name]
        blob = download_bytes(meta["browser_download_url"])
        if blob[:4] != b"\x7fELF":
            raise SystemExit(f"{name}: downloaded payload is not an ELF binary")
        sha = hashlib.sha256(blob).hexdigest()
        digest = meta.get("digest") or ""
        if digest.startswith("sha256:") and digest.split(":", 1)[1].lower() != sha:
            raise SystemExit(f"{name}: SHA-256 mismatch ({sha} != {digest})")
        out_path = dest_dir / name
        out_path.write_bytes(blob)
        print(f"[wheel_release_fetch] {tag}/{name} -> {out_path} ({len(blob)}B, sha256={sha[:16]}...)")

    return 0


if __name__ == "__main__":
    sys.exit(main())
