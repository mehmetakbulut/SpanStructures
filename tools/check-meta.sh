#!/usr/bin/env bash
# Fails if a file or folder in a Unity package has no .meta, if a .meta has no asset, or if a GUID repeats
# across the packages. Unity skips hidden entries and folders whose names end in ~.
set -euo pipefail
cd "$(dirname "$0")/.."
status=0
pkgs=()
for pkg in src/SpanStructures src/SpanStructures.Samples; do [ -d "$pkg" ] && pkgs+=("$pkg"); done
for pkg in "${pkgs[@]}"; do
while IFS= read -r -d '' path; do
  name="$(basename "$path")"
  case "$name" in *.meta) continue ;; esac
  case "$name" in *~) [ -d "$path" ] && continue ;; esac
  if [ ! -f "$path.meta" ]; then echo "missing meta: $path"; status=1; fi
done < <(find "$pkg" -mindepth 1 -not -name '.*' -print0)
while IFS= read -r -d '' meta; do
  if [ ! -e "${meta%.meta}" ]; then echo "orphan meta: $meta"; status=1; fi
done < <(find "$pkg" -name '*.meta' -print0)
done
dupes="$(find "${pkgs[@]}" -name '*.meta' -exec sed -n 's/^guid: //p' {} + | sort | uniq -d)"
if [ -n "$dupes" ]; then echo "duplicate GUIDs:"; echo "$dupes"; status=1; fi
bad="$(find "${pkgs[@]}" -name '*.meta' -exec grep -L -E '^guid: [0-9a-f]{32}$' {} + || true)"
if [ -n "$bad" ]; then echo "meta without a 32-hex GUID:"; echo "$bad"; status=1; fi
[ "$status" -eq 0 ] && echo "meta check passed"
exit "$status"
