#!/usr/bin/env bash
# Fetch f1tenth/f1tenth_racetracks (GPL-3.0) into an untracked cache directory.
#
# The tracks are external data under GPL-3.0. They are downloaded at runtime and
# must never be copied into the crates. The benchmark only parses the *.png,
# *.yaml and *.csv files; nothing from the download is ever executed, and this
# script extracts only those three file types.
#
# Usage: zoo/fetch_tracks.sh [cache_dir] [git_ref]
#   cache_dir defaults to <this dir>/cache/f1tenth_racetracks
#   git_ref   defaults to main
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
dest="${1:-$here/cache/f1tenth_racetracks}"
ref="${2:-main}"
url="https://codeload.github.com/f1tenth/f1tenth_racetracks/tar.gz/refs/heads/${ref}"

case "$ref" in
  *[!A-Za-z0-9._-]*) echo "bad ref: $ref" >&2; exit 2 ;;
esac

tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

echo "downloading $url"
curl --proto '=https' --tlsv1.2 -fsSL --max-filesize 200000000 -o "$tmp/tracks.tar.gz" "$url"

mkdir -p "$tmp/x"
# --no-same-owner/permissions: plain data files; wildcards keep only png/yaml/csv.
tar -xzf "$tmp/tracks.tar.gz" -C "$tmp/x" --no-same-owner --no-same-permissions \
    --wildcards '*.png' '*.yaml' '*.csv' 2>/dev/null || true

root="$(find "$tmp/x" -mindepth 1 -maxdepth 1 -type d | head -n1)"
if [ -z "$root" ]; then echo "archive had no top-level directory" >&2; exit 1; fi

rm -rf "$dest"
mkdir -p "$dest"
# Copy regular files only (no symlinks), one directory level per track.
find "$root" -mindepth 2 -maxdepth 2 -type f \( -name '*.png' -o -name '*.yaml' -o -name '*.csv' \) |
while IFS= read -r f; do
  track="$(basename "$(dirname "$f")")"
  case "$track" in *[!A-Za-z0-9._-]*) continue ;; esac
  mkdir -p "$dest/$track"
  cp --no-dereference --no-preserve=mode "$f" "$dest/$track/"
done
chmod -R a-x+X "$dest"

cat > "$dest/README.md" <<'README'
# f1tenth_racetracks cache (untracked)

Downloaded by `zoo/fetch_tracks.sh` from https://github.com/f1tenth/f1tenth_racetracks.

**License: GPL-3.0.** These files are third-party data. Do not copy them into the
`unicorn-zoo` or `unicorn-bench` crates or commit them. Only `*.png`, `*.yaml` and
`*.csv` were extracted; the benchmark parses them as data and executes nothing.
README

echo "tracks in $dest:"
ls "$dest"
