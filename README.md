# Span Structures

Allocation-free bounding volume hierarchies over spheres, in double precision, for .NET and Unity.

- `FlatBvh`: linear tree built in bulk with binned SAH. Refit, a degradation metric, and sphere, point, closest-ray, nearest-neighbor and pair queries.
- `DynamicTree`: AVL-balanced AABB tree with fattened proxies for incremental updates.
- `FlatSphereBvh`, `DynamicSphereTree`: array-backed owners of the two trees for managed code.
- Unity only: `NativeFlatBvh`, `NativeDynamicTree` and Burst jobs, in the optional assembly `SpanStructures.Unity`.

## Layout

```
src/SpanStructures/           Unity package and NuGet project in one folder (package.json, .meta files)
  Unity/                      optional Unity assembly SpanStructures.Unity: native containers and Burst jobs (not in the NuGet package)
src/SpanStructures.Samples/   second Unity package: EditMode tests of SpanStructures.Unity's Burst jobs against the managed code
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

The base package `com.mehmeta.span-structures` is all you need. The rest is optional:

- `src/SpanStructures/Unity`, part of the base package, provides ready-made types for Burst and the Jobs system. Unity compiles it once the project has the Burst and Collections packages.
- The samples package contains example Unity usage with tests.

### Native containers and Burst jobs

The types are in the `SpanStructures` namespace.

- `NativeFlatBvh`: a `FlatBvh` stored in `NativeList`s, with `Build`, `Update` (takes new spheres, then refits or rebuilds), `Set`, `Refit`, `RefitOrRebuild` and every query.
- `NativeDynamicTree`: a `DynamicTree` stored in `NativeList`s that grows on demand, with proxy edits and queries.
- Jobs: `FlatBvhBuildJob`, `FlatBvhUpdateJob` and `FlatBvhPairsJob`, and the parallel queries `FlatBvhQuerySpheresJob`, `FlatBvhQueryPointsJob`, `FlatBvhRayCastJob`, `FlatBvhNearestJob`, `DynamicTreeQuerySpheresJob`, `DynamicTreeQueryPointsJob` and `DynamicTreeRayCastJob`. Sphere and point queries write hits to a `NativeStream`, one foreach index per query. Ray and nearest queries write one `BvhHit` per query. All jobs use `FloatMode.Strict`, so their results equal the managed code's.

The containers' methods also work inside your own Burst jobs, with your own `IHitVisitor`. Mark the container field `[ReadOnly]` for queries, so query jobs can run at the same time.

```csharp
var tree = new NativeFlatBvh(spheres.Length, Allocator.Persistent);
var hits = new NativeStream(queries.Length, Allocator.TempJob);
JobHandle h = new FlatBvhUpdateJob { Tree = tree, Input = spheres }.Schedule(dependsOn);
h = new FlatBvhQuerySpheresJob { Tree = tree, Queries = queries, Hits = hits.AsWriter() }.Schedule(queries.Length, 32, h);
h.Complete();

NativeStream.Reader reader = hits.AsReader();
for (int q = 0; q < queries.Length; q++)
{
    int count = reader.BeginForEachIndex(q);
    for (int k = 0; k < count; k++) Use(q, reader.Read<int>()); // input index into spheres
    reader.EndForEachIndex();
}
hits.Dispose();
```

```csharp
[BurstCompile]
struct CountNeighborsJob : IJobParallelFor
{
    [ReadOnly] public NativeFlatBvh Tree;
    [ReadOnly] public NativeArray<Sphere4> Spheres;
    [WriteOnly] public NativeArray<int> Counts;

    public void Execute(int i)
    {
        Sphere4 s = Spheres[i];
        var visitor = new CountVisitor();
        Tree.QuerySphere(s.X, s.Y, s.Z, s.R, ref visitor);
        Counts[i] = visitor.Count;
    }
}
```

The package ships no generic jobs, so it needs no `[assembly: RegisterGenericJobType]`.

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
