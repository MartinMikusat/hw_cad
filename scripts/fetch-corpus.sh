#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
MANIFEST="$REPO_ROOT/tests/corpus/manifest.json"

python3 - "$REPO_ROOT" "$MANIFEST" <<'PY'
import hashlib, json, subprocess, sys, urllib.request, zipfile
from pathlib import Path

repo_root = Path(sys.argv[1])
manifest = json.loads(Path(sys.argv[2]).read_text(encoding="utf-8"))

def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()

for src in manifest["external_sources"]:
    dest = repo_root / src["dest"]
    sid = src["id"]
    if dest.exists() and any(dest.iterdir()):
        print(f"[skip] {sid} already present at {src['dest']}")
        continue
    dest.parent.mkdir(parents=True, exist_ok=True)
    kind = src["kind"]
    if kind == "git":
        commit = src.get("commit")
        print(f"[clone] {sid} -> {src['dest']} ({commit[:10] if commit else 'HEAD'})", flush=True)
        subprocess.run(["git", "clone", "--depth", "1", src["url"], str(dest)], check=True)
        if commit:
            cur = subprocess.check_output(["git", "-C", str(dest), "rev-parse", "HEAD"], text=True).strip()
            if not cur.startswith(commit):
                subprocess.run(["git", "-C", str(dest), "fetch", "--depth", "1", "origin", commit], check=True)
                subprocess.run(["git", "-C", str(dest), "checkout", "--detach", commit], check=True)
    elif kind == "zip":
        dest.mkdir(parents=True, exist_ok=True)
        archive = dest / Path(src["url"]).name
        print(f"[download] {sid} -> {archive.relative_to(repo_root)}", flush=True)
        urllib.request.urlretrieve(src["url"], archive)
        digest = sha256_file(archive)
        if digest != src["sha256"]:
            raise SystemExit(f"SHA-256 mismatch for {sid}: expected {src['sha256']}, got {digest}")
        with zipfile.ZipFile(archive) as zf:
            zf.extractall(dest)
        print(f"[ok] {sid} unpacked (sha256 verified)")
    else:
        raise SystemExit(f"Unsupported source kind: {kind}")

print("Corpus fetch complete.")
PY
