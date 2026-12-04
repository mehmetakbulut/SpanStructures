#!/usr/bin/env bash
# Writes a .meta with a new random GUID for each given file or folder that has none. Never overwrites.
# Usage: tools/new-meta.sh src/SpanStructures/NewFile.cs
set -euo pipefail
for path in "$@"; do
  path="${path%/}"
  [ -e "$path.meta" ] && { echo "exists: $path.meta"; continue; }
  guid="$(od -An -N16 -tx1 /dev/urandom | tr -d ' \n')"
  if [ -d "$path" ]; then
    importer="DefaultImporter"; folder=$'folderAsset: yes\n'
  else
    folder=""
    case "$path" in
      */package.json) importer="PackageManifestImporter" ;;
      *.cs) importer="MonoImporter" ;;
      *.asmdef) importer="AssemblyDefinitionImporter" ;;
      *.md|*.json|*.txt) importer="TextScriptImporter" ;;
      *.csproj) importer="DefaultImporter" ;;
      *) echo "unknown asset type: $path" >&2; exit 1 ;;
    esac
  fi
  {
    printf 'fileFormatVersion: 2\nguid: %s\n%s%s:\n  externalObjects: {}\n' "$guid" "$folder" "$importer"
    if [ "$importer" = "MonoImporter" ]; then
      printf '  serializedVersion: 2\n  defaultReferences: []\n  executionOrder: 0\n  icon: {instanceID: 0}\n'
    fi
    printf '  userData: \n  assetBundleName: \n  assetBundleVariant: \n'
  } > "$path.meta"
  echo "created: $path.meta"
done
