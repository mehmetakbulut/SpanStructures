#!/usr/bin/env bash
# Runs PortableBench on the Mono VM against the netstandard2.1 Release build of the library.
# Requires the .NET SDK; the .NET 8 Mono runtime pack is restored from nuget.org.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
out="$(mktemp -d)"
dotnet build "$here/../../src/SpanStructures" -c Release -nologo -v q
dotnet publish "$here/PortableBench.Mono.csproj" -c Release -o "$out" -nologo -v q
"$out/PortableBench.Mono"
