# Span Structures

Allocation-free bounding volume hierarchies over spheres and other primitives, in double precision, for .NET and Unity.

- `FlatBvh<T, TOps>`: linear tree built in bulk with binned SAH. Refit, a degradation metric, and sphere, point, closest-ray, nearest-neighbor and pair queries.
- `DynamicTree<T, TOps>`: AVL-balanced AABB tree with fattened proxies for incremental updates.
- `FlatPrimitiveBvh<T, TOps>`, `DynamicPrimitiveTree<T, TOps>`: array-backed owners of the two trees for managed code.
- `FlatBvh`, `DynamicTree`, `FlatSphereBvh` and `DynamicSphereTree` keep their sphere-only API.
- Unity only: `NativeFlatPrimitiveBvh<T, TOps>`, `NativeDynamicPrimitiveTree<T, TOps>`, the sphere owners `NativeFlatSphereBvh` and `NativeDynamicSphereTree`, and Burst jobs, in the optional assembly `SpanStructures.Unity`.

## Layout

```
src/SpanStructures/               Unity package and NuGet project in one folder (package.json, .meta files)
  Unity/                          optional Unity assembly SpanStructures.Unity: native containers and Burst jobs (not in the NuGet package)
  Samples~/                       Unity project that loads the package; its Assets/ is the package sample: EditMode tests of the Burst jobs
tests/SpanStructures.Tests/       xunit tests (net10.0)
tests/SpanStructures.Benchmarks/  BenchmarkDotNet suite, on CoreCLR and Mono
```

## Usage in Unity

Add the package with Window > Package Manager > + > Install package from git URL:

```
https://github.com/mehmetakbulut/SpanStructures.git?path=src/SpanStructures#main
```

or in `Packages/manifest.json`:

```json
"io.akbulut.span-structures": "https://github.com/mehmetakbulut/SpanStructures.git?path=src/SpanStructures#main"
```

The package needs Unity 6000.3 or later. The rest is optional:

- `src/SpanStructures/Unity` provides ready-made types for Burst and the Jobs system. Unity compiles it once the project has the Burst and Collections packages.
- The sample "Burst Job Tests" (Package Manager > Span Structures > Samples > Import) copies EditMode tests into `Assets/Samples`. They run the Burst jobs over spheres, `Aabb`, `Capsule`, `Triangle` and ops with a vertex buffer, compare every result with the managed trees, and compile only once the project has the Burst and Collections packages.

### Sample project

`src/SpanStructures/Samples~` is a Unity 6000.3 project. It loads the package from `../..` by a `file:` path and adds Burst and Collections. Its `Assets` folder is the sample above. Unity ignores folders whose names end in `~` when it imports the package. Open the project in the Editor and run Window > General > Test Runner > EditMode, or run the tests headless:

```
unity test src/SpanStructures/Samples~ --mode EditMode --output test-results.xml
```

### Native containers and Burst jobs

The types are in the `SpanStructures` namespace.

- `NativeFlatPrimitiveBvh<T, TOps>`: a `FlatBvh<T, TOps>` stored in `NativeList`s, with `Build`, `Update` (takes new primitives, then refits or rebuilds), `Set`, `Get`, `Refit`, `RefitOrRebuild`, `Degradation`, `SahCost` and every query. The Unity counterpart of `FlatPrimitiveBvh<T, TOps>`.
- `NativeDynamicPrimitiveTree<T, TOps>`: a `DynamicTree<T, TOps>` stored in `NativeList`s that grows on demand, with proxy edits, a `Reinserts` count and queries. The Unity counterpart of `DynamicPrimitiveTree<T, TOps>`.
- `NativeFlatSphereBvh` and `NativeDynamicSphereTree`: the same over `Sphere4`, like `FlatSphereBvh` and `DynamicSphereTree`.
- Both trees keep their `TOps` value and pass it to every call, so ops with context work: a vertex buffer in a `NativeArray` field is checked by the job system like the trees' own lists. Ray queries take a `RayQuery` or origin and direction; `BvhRay.ToRayQuery()` converts.
- Jobs over `NativeFlatPrimitiveBvh<T, TOps>`: `FlatBvhBuildJob<T, TOps>`, `FlatBvhUpdateJob<T, TOps>` and `FlatBvhPairsJob<T, TOps>`, and the parallel queries `FlatBvhQuerySpheresJob<T, TOps>`, `FlatBvhQueryPointsJob<T, TOps>`, `FlatBvhRayCastJob<T, TOps>` and `FlatBvhNearestJob<T, TOps>`.
- Jobs over `NativeDynamicPrimitiveTree<T, TOps>`: `DynamicTreeCreateJob<T, TOps>`, `DynamicTreeMoveJob<T, TOps>` and `DynamicTreeDestroyJob<T, TOps>`, and the parallel queries `DynamicTreeQuerySpheresJob<T, TOps>`, `DynamicTreeQueryPointsJob<T, TOps>` and `DynamicTreeRayCastJob<T, TOps>`.
- The same jobs over the sphere owners, named after them: `FlatSphereBvhBuildJob`, `FlatSphereBvhUpdateJob`, `FlatSphereBvhPairsJob`, `FlatSphereBvhQuerySpheresJob`, `FlatSphereBvhQueryPointsJob`, `FlatSphereBvhRayCastJob`, `FlatSphereBvhNearestJob`, `DynamicSphereTreeCreateJob`, `DynamicSphereTreeMoveJob`, `DynamicSphereTreeDestroyJob`, `DynamicSphereTreeQuerySpheresJob`, `DynamicSphereTreeQueryPointsJob` and `DynamicSphereTreeRayCastJob`.
- Sphere and point queries write hits to a `NativeStream`, one foreach index per query. Ray and nearest queries write one `BvhHit` per query. All jobs use `FloatMode.Strict`, so their results equal the managed code's.

The containers' methods also work inside your own Burst jobs, with your own `IHitVisitor`. Mark the container field `[ReadOnly]` for queries, so query jobs can run at the same time.

```csharp
var tree = new NativeFlatSphereBvh(spheres.Length, Allocator.Persistent);
var hits = new NativeStream(queries.Length, Allocator.TempJob);
JobHandle h = new FlatSphereBvhUpdateJob { Tree = tree, Input = spheres }.Schedule(dependsOn);
h = new FlatSphereBvhQuerySpheresJob { Tree = tree, Queries = queries, Hits = hits.AsWriter() }.Schedule(queries.Length, 32, h);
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
    [ReadOnly] public NativeFlatSphereBvh Tree;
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

```csharp
var tree = new NativeFlatPrimitiveBvh<Aabb, AabbOps>(boxes.Length, Allocator.Persistent);
JobHandle h = new FlatBvhBuildJob<Aabb, AabbOps> { Tree = tree, Input = boxes }.Schedule(dependsOn);
h = new FlatBvhRayCastJob<Aabb, AabbOps> { Tree = tree, Rays = rays, Results = hits }.Schedule(rays.Length, 32, h);
```

Burst compiles a generic job for the type arguments it sees where a non-generic method creates it, as above. A job created inside a generic method, or scheduled from Burst code, needs its type arguments named once so that Burst finds it:

```csharp
[assembly: RegisterGenericJobType(typeof(FlatBvhBuildJob<Aabb, AabbOps>))]
```

The sphere jobs are not generic and need no registration.

## Primitives

`T` is the primitive struct and `TOps` the struct implementing `IPrimitiveOps<T>`, its geometry.

| Primitive | Ops | Size | Notes |
|---|---|---|---|
| `Sphere4` | `SphereOps` | 32 B | `R <= 0` contains no point; a negative R shrinks every match by \|R\|. A point set is a set of spheres with `R = 0` |
| `Aabb` | `AabbOps` | 48 B | open predicates, unlike the node box `Box3`; Min > Max on any axis is invalid; a flat box contains no point but is hit by rays and overlaps what it penetrates |
| `Capsule` | `CapsuleOps` | 64 B | points within R of segment AB, padded to two double4s; A == B gives bit-identical results to `Sphere4`; DynamicTree margins are relative to R |
| `Triangle` | `TriangleOps` | 72 B | two-sided, no interior: unsigned distance, contains no point, never in a pair; watertight closed rays; a zero normal is invalid |

Every primitive follows one rule, stated in full on `IPrimitiveOps<T>`:

- Each predicate follows from the signed distance `Distance` (negative inside): sphere overlap is `Distance < r`, point containment is `Distance < 0`, and a pair overlaps when one penetrates the other.
- Overlaps are open (touching does not count). Rays are closed: a tangent ray hits, and an origin on or inside the shape hits at 0.
- NaN or invalid primitives never match. Pair tests give bitwise the same answer in either order.
- `QuerySphere`, `RayCastClosest` and `Nearest` widen node pruning by `FlatBvh.Slack` (1 + 2^-40), so a primitive whose exact distance rounds a few ulps below its box is still found and still competes for ties. Primitives are compared exactly.

## Core design

- Data is unmanaged structs only.
  - `FlatBvhNode` and `DynamicTreeNode` are 64 bytes.
  - `Sphere4` is 32 bytes, laid out like `double4`.
- Algorithms are static methods over `Span<T>`/`ReadOnlySpan<T>`. Storage lifecycle, including its growth, belongs to the caller.
- No allocations, exceptions, recursion or LINQ.
  - Build and traversal use fixed `stackalloc` stacks of `StackSize` (128) entries.
  - The builder stops using SAH below depth 48 and `DynamicTree` is AVL-balanced, so the stacks cannot overflow.
- Queries report input indices to generic struct visitors (`IHitVisitor`, `IPairVisitor`). Each caller maps indices to its own payload.
- Primitive geometry lives in an ops struct passed by `ref`, whose methods take the primitive `in`. Methods on the primitive itself would copy it at every call on Mono and IL2CPP, which keep the defensive copy C# makes for `ReadOnlySpan<T>` elements. The ops can carry unmanaged context, such as a vertex buffer.
- The generic code lives on generic static classes (`FlatBvh<T, TOps>`), so arrays and spans convert to the span parameters and visitor types are still inferred.
- With IL2CPP's "Faster (smaller) builds" setting, full generic sharing may share code across value-type instantiations and slow `FlatBvh<T, TOps>` down; prefer "Faster runtime" until this is measured.
- The tests enforce the struct sizes, the absence of references and zero managed allocation. Golden hashes pin sphere trees and results bit-for-bit.

## Benchmarks

`tests/SpanStructures.Benchmarks` measures flat build, set and refit, dynamic proxy moves, sphere, point, closest-ray and nearest queries, and overlapping pairs, for each primitive at 1,000, 10,000 and 100,000 items. Run it from that folder; arguments go to BenchmarkDotNet:

```bash
dotnet run -c Release -f net10.0 -- --filter '*'
dotnet run -c Release -f net10.0 -- --filter '*Sphere4*' --job short
dotnet run -c Release -f net10.0 -- --filter '*' --runtimes net10.0 mono80
```

`mono80` runs on the Mono VM of .NET 8 against the library's netstandard2.1 build, as Unity's Mono runs code that Burst does not compile. Results go to `BenchmarkDotNet.Artifacts/`.

## Continuous integration

`.github/workflows/ci.yml` runs two jobs on every pull request: `.NET build and test` builds the solution, runs the xunit tests and packs the NuGet package, and `Unity build and test` checks the `.meta` files and runs the EditMode tests of the sample project through GameCI.

## Footnote

### License

Provided "as is" under MIT License without warranty.

Copyright (c) Mehmet Akbulut

DynamicTree contains code ported from Box2D, also distributed under MIT License.

For third party license notices, see [THIRD-PARTY-NOTICES.md](https://github.com/mehmetakbulut/SpanStructures/blob/main/src/SpanStructures/THIRD-PARTY-NOTICES.md).

### AI Disclaimer

This was originally a collection of algorithms and data structures developed for a private codebase. Claude agents were used to extract to a standalone project, expand test suite, add support for non-spherical primitives, and polish for an open-source release.
