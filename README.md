# Span Structures

Allocation-free bounding volume hierarchies over spheres, in double precision, for .NET and Unity.

- `FlatBvh`: linear tree built in bulk with binned SAH. Refit, a degradation metric, and sphere, point, closest-ray, nearest-neighbor and pair queries.
- `DynamicTree`: AVL-balanced AABB tree with fattened proxies for incremental updates.
- `FlatSphereBvh`, `DynamicSphereTree`: array-backed owners of the two trees for managed code.

## Layout

```
src/SpanStructures/           Unity package and NuGet project in one folder (package.json, .meta files)
src/SpanStructures.Samples/   second Unity package: Burst jobs and an EditMode test against the managed code
tests/SpanStructures.Tests/   xunit tests (net10.0)
bench/                        PortableBench: the same benchmark on CoreCLR (PortableBench.csproj) and Mono (Mono/)
```

## Usage in Unity

Add the packages with Window > Package Manager > + > Install package from git URL:

```
https://gitlab.com/MehmetA/mbvh.git?path=src/SpanStructures#main
https://gitlab.com/MehmetA/mbvh.git?path=src/SpanStructures.Samples#main
```

or in `Packages/manifest.json`:

```json
"com.mehmeta.span-structures": "https://gitlab.com/MehmetA/mbvh.git?path=src/SpanStructures#main",
"com.mehmeta.span-structures.samples": "https://gitlab.com/MehmetA/mbvh.git?path=src/SpanStructures.Samples#main"
```

The base package `com.mehmeta.span-structures` is all you need. The samples package is optional: it contains example Unity usage with tests.

## Core design

- Data is unmanaged structs only.
  - `FlatBvhNode` and `DynamicTreeNode` are 64 bytes.
  - `Sphere4` is 32 bytes, laid out like `double4`.
- Algorithms are static methods over `Span<T>`/`ReadOnlySpan<T>`. Storage lifecycle, including its growth, belongs to the caller.
- No allocations, exceptions, recursion or LINQ.
  - Build and traversal use fixed `stackalloc` stacks of `StackSize` (128) entries.
  - The builder stops using SAH below depth 48 and `DynamicTree` is AVL-balanced, so the stacks cannot overflow.
- Queries report input indices to generic struct visitors (`IHitVisitor`, `IPairVisitor`). Each caller maps indices to its own payload.
- The tests enforce the struct sizes, the absence of references and zero managed allocation.

## Footnote

Provided "as is" under MIT License without warranty.

Copyright (c) Mehmet Akbulut

DynamicTree contains code ported from Box2D, also distributed under MIT License.

For third party license notices, see [THIRD-PARTY-NOTICES.md](src/SpanStructures/THIRD-PARTY-NOTICES.md).
