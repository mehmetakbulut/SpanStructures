#!/usr/bin/env bash
# Fails if a file or folder in the Unity package or its sample has no .meta, if a .meta has no asset, or if a GUID
# repeats. Unity skips hidden entries and folders whose names end in ~, so the package check prunes them; the sample
# project's Assets folder, which Package Manager imports into projects, is checked on its own.
set -euo pipefail
cd "$(dirname "$0")/.."
status=0
roots=()
for root in src/SpanStructures "src/SpanStructures/Samples~/Assets"; do [ -d "$root" ] && roots+=("$root"); done
list() { find "$1" -mindepth 1 \( -name '.*' -o -type d -name '*~' \) -prune -o "${@:2}" -print0; }
for root in "${roots[@]}"; do
while IFS= read -r -d '' path; do
  if [ ! -f "$path.meta" ]; then echo "missing meta: $path"; status=1; fi
done < <(list "$root" -not -name '*.meta')
while IFS= read -r -d '' meta; do
  if [ ! -e "${meta%.meta}" ]; then echo "orphan meta: $meta"; status=1; fi
done < <(list "$root" -name '*.meta')
done
metas() { for root in "${roots[@]}"; do list "$root" -name '*.meta'; done; }
dupes="$(metas | xargs -0 sed -n 's/^guid: //p' | sort | uniq -d)"
if [ -n "$dupes" ]; then echo "duplicate GUIDs:"; echo "$dupes"; status=1; fi
bad="$(metas | xargs -0 grep -L -E '^guid: [0-9a-f]{32}$' || true)"
if [ -n "$bad" ]; then echo "meta without a 32-hex GUID:"; echo "$bad"; status=1; fi
[ "$status" -eq 0 ] && echo "meta check passed"
exit "$status"
