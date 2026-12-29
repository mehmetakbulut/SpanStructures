# Span Structures

Allocation-free bounding volume hierarchies over spheres and other primitives, in double precision, for .NET and Unity.

- Flat BVH: linear tree built in bulk with binned SAH. Refit, a degradation metric, and sphere, point, volume, closest-ray, any-hit ray, shape-cast, nearest-neighbor and pair queries.
- Dynamic tree: AVL-balanced AABB tree with fattened proxies for incremental updates. Sphere, point, volume, ray and shape-cast queries.

Each tree comes as static methods over spans you allocate, and as an owner class that holds its arrays for you. Both exist for any primitive and as a shorthand for spheres:

| | Any primitive | Spheres |
|---|---|---|
| Flat BVH, static | `FlatBvh<T, TOps>` | `FlatBvh` |
| Flat BVH, owner | `FlatPrimitiveBvh<T, TOps>` | `FlatSphereBvh` |
| Dynamic tree, static | `DynamicTree<T, TOps>` | `DynamicTree` |
| Dynamic tree, owner | `DynamicPrimitiveTree<T, TOps>` | `DynamicSphereTree` |

Unity only: `NativeFlatPrimitiveBvh<T, TOps>`, `NativeDynamicPrimitiveTree<T, TOps>`, the sphere owners `NativeFlatSphereBvh` and `NativeDynamicSphereTree`, and Burst jobs, in the assembly `SpanStructures.Unity`.

## Layout

```
src/SpanStructures/               Unity package and NuGet project in one folder (package.json, .meta files)
  Unity/                          Unity assembly SpanStructures.Unity: native containers and Burst jobs (not in the NuGet package)
  Samples~/                       Unity project that loads the package; its Assets/ is the package sample: EditMode tests of the Burst jobs
tests/SpanStructures.Tests/       xunit tests (net10.0)
tests/SpanStructures.Benchmarks/  BenchmarkDotNet suite, on CoreCLR and Mono
```

## Usage in .NET

```bash
dotnet add package SpanStructures
```

The package targets .NET Standard 2.1 and .NET 10 and has no dependencies.

```csharp
using SpanStructures;

var spheres = new Sphere4[]
{
    new Sphere4(0, 0, 0, 1),
    new Sphere4(5, 0, 0, 1),
    new Sphere4(5.5, 0, 0, 1),
};

// Static set: build once, then move primitives and refit.
var bvh = new FlatSphereBvh();
bvh.Build(spheres);

int hit = bvh.RayCastClosest(-10, 0, 0, 1, 0, 0, maxT: 100, out double t); // 0, at t = 9
int nearest = bvh.Nearest(4, 3, 0, out double distance);                   // 1

// Sphere and point queries call Hit(index) on a struct visitor for each match,
// where index is the position in the array passed to Build.
var count = new CountVisitor();
bvh.QuerySphere(5, 0, 0, 0.25, ref count);                                 // count.Count == 2
var pairs = new PrintPairs();
bvh.ForEachOverlappingPair(ref pairs);                                     // 1 2

// A volume query visits what overlaps a volume you define; see "Volume queries".
var volume = new BoxVolume { Box = new Aabb(4, -1, -1, 7, 1, 1) };
count = new CountVisitor();
bvh.Query(ref volume, ref count);                                          // count.Count == 2

// A shape cast finds what a moving shape touches first; see "Shape casts".
var cast = new SphereCast(-10, 0, 0, 1, 0, 0, r: 0.5);
int first = bvh.CastClosest(ref cast, maxT: 100, out double castT);        // 0, at castT = 8.5

bvh.Set(0, new Sphere4(4, 0, 0, 1));
bvh.RefitOrRebuild(); // rebuilds only when the refitted tree has degraded

// Changing set: proxies are created, moved and destroyed one at a time.
var tree = new DynamicSphereTree(marginAbsolute: 0.1);
int id = tree.CreateProxy(spheres[0], userData: 42);
tree.MoveProxy(id, new Sphere4(0.05, 0, 0, 1)); // false: still inside its fattened box
tree.DestroyProxy(id);

// A pair visitor receives the input indices of each overlapping pair once.
struct PrintPairs : IPairVisitor
{
    public void Pair(int a, int b) => System.Console.WriteLine($"{a} {b}");
}

// A volume is a node test and an exact test. This one is a box over spheres.
struct BoxVolume : IVolumeQuery<Sphere4>
{
    public Aabb Box;
    public bool MayOverlap(in Box3 nodeBox) => new AabbOps().MayOverlap(Box, nodeBox);
    public bool Overlaps(in Sphere4 s) => Box.OverlapsSphere(s.X, s.Y, s.Z, s.R);
}
```

The owners are thin: they hold the arrays and call the static methods of `FlatBvh<T, TOps>` and `DynamicTree<T, TOps>`, which work on any `Span<T>` the caller owns.

## Usage in Unity

Add the package with Window > Package Manager > + > Install package from git URL:

```
https://github.com/mehmetakbulut/SpanStructures.git?path=src/SpanStructures#v0.1.0
```

or in `Packages/manifest.json`:

```json
"io.akbulut.span-structures": "https://github.com/mehmetakbulut/SpanStructures.git?path=src/SpanStructures#v0.1.0"
```

The package needs Unity 6000.7 or later.

- `src/SpanStructures/Unity` provides ready-made types for Burst and the Jobs system.
- The sample "Burst Job Tests" (Package Manager > Span Structures > Samples > Import) copies EditMode tests into `Assets/Samples`. They run the Burst jobs over spheres, `Aabb`, `Capsule`, `Triangle`, `Shape` and ops with a vertex buffer, compare every result with the managed trees, and compile once the project has the Test Framework package.

### Sample project

`src/SpanStructures/Samples~` is a Unity 6000.7 project. It loads the package from `../..` by a `file:` path and adds the Test Framework. Its `Assets` folder is the sample above. Unity ignores folders whose names end in `~` when it imports the package. Open the project in the Editor and run Window > General > Test Runner > EditMode, or run the tests headless:

```
unity test src/SpanStructures/Samples~ --mode EditMode --output test-results.xml
```

### Native containers and Burst jobs

The types are in the `SpanStructures` namespace.

- `NativeFlatPrimitiveBvh<T, TOps>`: a `FlatBvh<T, TOps>` stored in `NativeList`s, with `Build`, `Update` (takes new primitives, then refits or rebuilds), `Set`, `Get`, `Refit`, `RefitOrRebuild`, `Degradation`, `SahCost` and every query. The Unity counterpart of `FlatPrimitiveBvh<T, TOps>`.
- `NativeDynamicPrimitiveTree<T, TOps>`: a `DynamicTree<T, TOps>` stored in `NativeList`s that grows on demand, with proxy edits, a `Reinserts` count and queries. The Unity counterpart of `DynamicPrimitiveTree<T, TOps>`.
- `NativeFlatSphereBvh` and `NativeDynamicSphereTree`: the same over `Sphere4`, like `FlatSphereBvh` and `DynamicSphereTree`.
- Both trees keep their `TOps` value and pass it to every call, so ops with context work: a vertex buffer in a `NativeArray` field is checked by the job system like the trees' own lists. Ray queries take a `RayQuery` or origin and direction; `BvhRay.ToRayQuery()` converts.
- Jobs over `NativeFlatPrimitiveBvh<T, TOps>`: `FlatBvhBuildJob<T, TOps>`, `FlatBvhUpdateJob<T, TOps>` and `FlatBvhPairsJob<T, TOps>`, and the parallel queries `FlatBvhQuerySpheresJob<T, TOps>`, `FlatBvhQueryPointsJob<T, TOps>`, `FlatBvhRayCastJob<T, TOps>`, `FlatBvhRayCastAnyJob<T, TOps>` and `FlatBvhNearestJob<T, TOps>`.
- Jobs over `NativeDynamicPrimitiveTree<T, TOps>`: `DynamicTreeCreateJob<T, TOps>`, `DynamicTreeMoveJob<T, TOps>` and `DynamicTreeDestroyJob<T, TOps>`, and the parallel queries `DynamicTreeQuerySpheresJob<T, TOps>`, `DynamicTreeQueryPointsJob<T, TOps>`, `DynamicTreeRayCastJob<T, TOps>` and `DynamicTreeRayCastAnyJob<T, TOps>`.
- The same jobs over the sphere owners, named after them: `FlatSphereBvhBuildJob`, `FlatSphereBvhUpdateJob`, `FlatSphereBvhPairsJob`, `FlatSphereBvhQuerySpheresJob`, `FlatSphereBvhQueryPointsJob`, `FlatSphereBvhRayCastJob`, `FlatSphereBvhRayCastAnyJob`, `FlatSphereBvhNearestJob`, `DynamicSphereTreeCreateJob`, `DynamicSphereTreeMoveJob`, `DynamicSphereTreeDestroyJob`, `DynamicSphereTreeQuerySpheresJob`, `DynamicSphereTreeQueryPointsJob`, `DynamicSphereTreeRayCastJob` and `DynamicSphereTreeRayCastAnyJob`.
- Sphere and point queries write hits to a `NativeStream`, one foreach index per query. Closest-ray and nearest queries write one `BvhHit` per query, any-hit rays one `bool`. All jobs use `FloatMode.Strict`, so their results equal the managed code's.

The containers' methods also work inside your own Burst jobs, with your own `IHitVisitor`, `IRayFilter`, `IVolumeQuery<T>` or `ICastQuery<T>`. There are no ready-made jobs for shape casts yet. Mark the container field `[ReadOnly]` for queries, so query jobs can run at the same time.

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

## Core design

- Data is unmanaged structs only.
  - `FlatBvhNode` and `DynamicTreeNode` are 64 bytes.
  - `Sphere4` is 32 bytes, laid out like `double4`.
- Algorithms are static methods over `Span<T>`/`ReadOnlySpan<T>`. Storage lifecycle, including its growth, belongs to the caller.
- No allocations, exceptions, recursion or LINQ.
  - Build and traversal use fixed `stackalloc` stacks of 128 entries.
  - The builder stops using SAH below depth 48 and `DynamicTree` is AVL-balanced, so the stacks cannot overflow.
- Queries report input indices to generic struct visitors (`IHitVisitor`, `IPairVisitor`). Each caller maps indices to its own payload. Ray casts and shape casts take an optional `IRayFilter`, volume queries an `IVolumeQuery<T>` and shape casts an `ICastQuery<T>`, also generic structs.
- Primitive geometry lives in an ops struct passed by `ref`, whose methods take the primitive `in`. Methods on the primitive itself would copy it at every call on Mono and IL2CPP, which keep the defensive copy C# makes for `ReadOnlySpan<T>` elements. The ops can carry unmanaged context, such as a vertex buffer.
- The generic code lives on generic static classes (`FlatBvh<T, TOps>`), so arrays and spans convert to the span parameters and visitor types are still inferred.
- With IL2CPP's "Faster (smaller) builds" setting, full generic sharing may share code across value-type instantiations and slow `FlatBvh<T, TOps>` down; prefer "Faster runtime" until this is measured.
- The tests enforce the struct sizes, the absence of references and zero managed allocation. Golden hashes pin sphere trees and results.

## Primitives

`T` is the primitive struct and `TOps` the struct implementing `IPrimitiveOps<T>`, its geometry.

| Primitive | Ops | Size | Notes |
|---|---|---|---|
| `Sphere4` | `SphereOps` | 32 B | `R <= 0` contains no point; a negative R shrinks every match by \|R\|. A point set is a set of spheres with `R = 0` |
| `Aabb` | `AabbOps` | 48 B | open predicates, unlike the node box `Box3`; Min > Max on any axis is invalid; a flat box contains no point but is hit by rays and overlaps what it penetrates |
| `Capsule` | `CapsuleOps` | 64 B | points within R of segment AB, padded to two double4s; A == B is a sphere; DynamicTree margins are relative to R |
| `Triangle` | `TriangleOps` | 72 B | two-sided, no interior: unsigned distance, contains no point, never overlaps another triangle; watertight closed rays; a zero normal is invalid |
| `Shape` | `ShapeOps` | 80 B | any one of the four above behind a type tag, for [mixed scenes](#mixed-scenes); `default(Shape)` matches nothing |

Every primitive follows one rule, stated in full on `IPrimitiveOps<T>`:

- Each predicate follows from the signed distance `Distance` (negative inside): sphere overlap is `Distance < r`, point containment is `Distance < 0`, and a pair overlaps when one penetrates the other.
- Touching is not an overlap, but it is a ray hit: a tangent ray hits, a ray that starts on or inside a shape hits at 0, and a hit at exactly `maxT` counts.
- NaN or invalid primitives never match. Pair tests are symmetric.
- `QuerySphere`, `RayCastClosest`, `RayCastAny` and `Nearest` widen node pruning by `FlatBvh.Slack` (1 + 2^-40), so a primitive whose exact distance rounds a few ulps below its box is still found and still competes for ties. Primitives are compared exactly.

### Mixed scenes

A tree holds one primitive type. To keep spheres, boxes, capsules and triangles in one tree, store them as `Shape` and use `ShapeOps`. A `Shape` holds one primitive and a `Type` that says which.

```csharp
var shapes = new Shape[]
{
    new Sphere4(0, 0, 0, 1),                // each primitive converts to a Shape
    new Aabb(0.5, -1, -1, 3, 1, 1),
    new Capsule(2, 0, 0, 6, 0, 0, 0.5),
    new Triangle(5, -1, -1, 5, 1, -1, 5, 0, 1),
};
var bvh = new FlatPrimitiveBvh<Shape, ShapeOps>();
bvh.Build(shapes);

int hit = bvh.RayCastClosest(9, 0, -0.8, -1, 0, 0, maxT: 100, out double t); // 3, at t = 4
var pairs = new PrintPairs();
bvh.ForEachOverlappingPair(ref pairs);                                       // 0 1, 1 2 and 2 3
if (bvh.Get(hit).Type == ShapeType.Triangle) Use(bvh.Get(hit).Triangle);
```

- Each shape behaves like its primitive in the table above.
- Only the primitive specified by the `Type` field is valid: `shape.Sphere` when `Type` is `ShapeType.Sphere`.
- Creating a shape from a primitive sets `Type`: `new Shape(sphere)` or `Shape s = sphere;`.
- `default(Shape)` is empty: no query or pair reports it. Use it for an unused slot, so the other shapes keep their indices.
- Pairs are reported between any two shapes except two triangles. Two shapes overlap when one enters the other; touching is not enough.
- A triangle is a surface with no inside. It overlaps a sphere, box or capsule that it enters. Two triangles never overlap, even when they cross.
- A flat box has no inside either: no triangle overlaps it, and no capsule with `R <= 0`.
- One `Shape` tree answers queries 1.3 to 4 times faster than a tree per type, and builds 1.5 to 2.3 times slower. See the [mixed scene benchmarks](tests/SpanStructures.Benchmarks/MixedScene.md).

## Volume queries

`Query` finds the primitives in a volume you define, such as a box, a frustum or a cylinder. The volume is a struct that implements `IVolumeQuery<T>` for the primitive type `T` of the tree:

- `MayOverlap(in Box3 nodeBox)` is the node test. False skips everything in that box.
- `Overlaps(in T item)` is the exact test of one primitive.

`Query` is on both trees, their owners and the native containers. It reports hits to an `IHitVisitor`, as `QuerySphere` does, and the visitor can stop it. The volume is passed by `ref`, so it can hold context.

The trees trust the two tests. If a volume breaks one of these rules, a query can miss primitives:

- `MayOverlap` is true for the box of every primitive that `Overlaps` accepts: its `Bounds` in a flat tree and its `FatBounds` in a dynamic tree.
- If `MayOverlap` is true for a box, it is true for every box that contains it.
- Both hold for the computed values. `Query` adds no slack, unlike `QuerySphere`. If the two tests can round differently, let `Overlaps` also require `MayOverlap` of the primitive's bounds.
- `Overlaps` is false for a primitive that is invalid or has a NaN field. A test that only rejects, such as `if (d < -r) return false;`, accepts NaN.
- `MayOverlap` does not return false because of a NaN. A node box can be unbounded, and 0 * infinity is NaN.

### Primitive as the volume

`PrimitiveVolume<T, TOps>` is a ready-made volume of primitive types. Using `Shape`, it can work on any primitive:

```csharp
var volume = new PrimitiveVolume<Shape, ShapeOps>(new Aabb(4, -2, -2, 8, 2, 2));
var count = new CountVisitor();
bvh.Query(ref volume, ref count);                                            // count.Count == 2
```

## Shape casts

`CastClosest` finds the first primitive a moving shape touches, and how far the shape travels before it does. `CastAny` only says whether it touches anything within `maxT`. Both are on the two trees, their owners and the native containers, and take an optional `IRayFilter`.

```csharp
var cast = new SphereCast(ox, oy, oz, dx, dy, dz, r: 0.5);     // the direction is normalized
int hit = bvh.CastClosest(ref cast, maxT: 100, out double t);  // input index or -1; the center is at origin + t * direction
bool blocked = bvh.CastAny(ref cast, maxT: 100);
```

`SphereCast` is a sphere that moves along a ray. It works on a tree of any built-in primitive, `Shape` included.

- A cast follows the rules of a ray cast: touching is a hit, a shape that touches at the start hits at 0, a hit at exactly `maxT` counts, and ties go to the lowest index.
- With `r = 0` a sphere cast gives the results of the ray cast, bit for bit. A negative or NaN radius hits nothing.
- The distances are exact up to rounding. None is found by iteration.
- The exact tests are public: `SweepSphere(in RayQuery, double r)` on `Sphere4`, `Aabb`, `Capsule` and `Triangle`.

| Primitive | Sphere of radius r against it |
|---|---|
| `Sphere4` | the ray against the sphere of radius `R + r` |
| `Capsule` | the ray against the capsule of radius `R + r` |
| `Aabb` | the ray against the box grown by r; beside an edge or a corner, against the capsules of radius r around the edges there |
| `Triangle` | the ray against the plane moved by r, if it arrives inside the triangle; otherwise against the spheres and cylinders of radius r around the vertices and edges |

### Casting your own shape

A cast is a struct that implements `ICastQuery<T>` for the primitive type `T` of the tree, as a volume implements `IVolumeQuery<T>`:

- `Enter(in Box3 nodeBox, double tMax)` is the node test: a distance no item in the box can be hit before, or +infinity to skip the box.
- `Hit(in T item)` is the exact test: the distance at which the shape first touches the item, or +infinity.

The trees run the ray traversal with these two tests in place of the ray's. For a primitive type of your own, write `Hit` and call `SphereCast.Enter` for the node test. The rules are on `ICastQuery<T>`.

## SIMD

| Operation | Tree | Primitives | .NET 10 x86-64 | .NET 10 ARM64 | Burst x86-64 | Burst ARM64 |
|:--|:--|:--|:--|:--|:--|:--|
| Build and refit: bounds of primitives | flat | `Sphere4`, `Aabb`, `Capsule` | SIMD | SIMD | SIMD | SIMD |
| Build and refit: bounds of primitives | flat | `Triangle` | Partial | Partial | Partial | Partial |
| Build and refit: merging node boxes | flat | all | SIMD | SIMD | SIMD | SIMD |
| Insert, remove, reinsert: merging node boxes | dynamic | all | SIMD | SIMD | SIMD | SIMD |
| Move within the margin | dynamic | all | Scalar | Scalar | Scalar | Scalar |
| Closest ray: node test | both | all | SIMD | SIMD | SIMD | SIMD |
| Any-hit ray: node test | both | all | SIMD | SIMD | Partial | Scalar |
| Sphere query: node test | both | all | SIMD | SIMD | Partial | Partial |
| Point query: node test | both | all | SIMD | SIMD | Partial | Partial |
| Nearest: node test | flat | all | SIMD | SIMD | SIMD | SIMD |
| Pairs: node test | flat | `Aabb`, `Capsule` | SIMD | SIMD | SIMD | SIMD |
| Pairs: node test | flat | `Sphere4` | SIMD | SIMD | Partial | Partial |
| Exact tests on primitives, in every query | both | all | Scalar | Scalar | Scalar | Scalar |

- "Partial" means that some axes or steps stay scalar. Burst can still vectorize a few instructions in the rows marked "Scalar".
- `Shape` follows the primitive it holds, except that the node test of a triangle in pairs is scalar.
- `Query` runs the node test of the caller's volume, so it is as vectorized as that code. `CastClosest` and `CastAny` run the node test of the cast; `SphereCast` uses the ray's node test on a grown box.
- .NET on x86-64 needs AVX2 and is scalar without it. Rays parallel to an axis plane use the scalar node test everywhere.
- The Burst columns come from the machine code of Burst 1.8.31 for AVX2 and ARMv8-A. Its SSE2 code has narrower vectors and leaves more of the partial rows scalar. Another version can choose differently.
- Unity code outside Burst (Mono, IL2CPP) as well as the netstandard2.1 library use the scalar code.

## Benchmarks

`tests/SpanStructures.Benchmarks` measures flat build, set and refit, dynamic proxy moves, sphere, point, closest-ray, any-hit ray and nearest queries, and overlapping pairs, for each primitive at 1,000, 10,000 and 100,000 items.

```bash
dotnet run -c Release -f net10.0 --project tests/SpanStructures.Benchmarks -- --filter '*'
dotnet run -c Release -f net10.0 --project tests/SpanStructures.Benchmarks -- --filter '*Sphere4*' --job short
dotnet run -c Release -f net10.0 --project tests/SpanStructures.Benchmarks -- --filter '*' --runtimes net10.0 mono80
```

### Results

BenchmarkDotNet 0.15.8, 5 warm-up and 15 measured iterations, on a 4-vCPU Intel Xeon cloud VM at 2.10 GHz (Ubuntu 24.04).

.NET 10.0.11, CoreCLR with AVX2:

| Primitive | N | Flat build | Flat set + refit | Dynamic move | Sphere query | Point query | Closest ray | Nearest | Pairs |
|:--|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| Sphere4 | 1,000 | 305 µs | 6.98 µs | 6.01 µs | 0.69 µs | 0.11 µs | 0.45 µs | 0.33 µs | 74.1 µs |
| Sphere4 | 10,000 | 4.44 ms | 94.6 µs | 80.6 µs | 1.05 µs | 0.18 µs | 1.05 µs | 0.48 µs | 1.33 ms |
| Sphere4 | 100,000 | 54.2 ms | 1.66 ms | 920 µs | 1.72 µs | 0.34 µs | 3.35 µs | 0.97 µs | 15.6 ms |
| Aabb | 1,000 | 471 µs | 10.5 µs | 6.26 µs | 1.02 µs | 0.11 µs | 0.47 µs | 0.47 µs | 48.0 µs |
| Aabb | 10,000 | 4.89 ms | 140 µs | 88.9 µs | 1.40 µs | 0.18 µs | 1.02 µs | 0.64 µs | 1.19 ms |
| Aabb | 100,000 | 71.6 ms | 2.07 ms | 1.10 ms | 2.34 µs | 0.40 µs | 2.83 µs | 1.13 µs | 14.8 ms |
| Capsule | 1,000 | 335 µs | 9.19 µs | 9.31 µs | 0.90 µs | 0.11 µs | 0.53 µs | 0.41 µs | 115 µs |
| Capsule | 10,000 | 4.92 ms | 129 µs | 220 µs | 1.29 µs | 0.18 µs | 1.23 µs | 0.56 µs | 1.63 ms |
| Capsule | 100,000 | 72.1 ms | 3.03 ms | 3.00 ms | 2.16 µs | 0.47 µs | 4.16 µs | 1.09 µs | 20.2 ms |
| Triangle | 1,000 | 589 µs | 14.1 µs | 21.1 µs | 1.51 µs | 0.09 µs | 0.60 µs | 0.63 µs | 0.35 µs |
| Triangle | 10,000 | 7.90 ms | 174 µs | 226 µs | 2.00 µs | 0.18 µs | 1.38 µs | 0.79 µs | 3.30 µs |
| Triangle | 100,000 | 124 ms | 3.14 ms | 2.43 ms | 3.07 µs | 0.29 µs | 4.44 µs | 1.38 µs | 31.7 µs |

.NET 8.0.30, Mono:

| Primitive | N | Flat build | Flat set + refit | Dynamic move | Sphere query | Point query | Closest ray | Nearest | Pairs |
|:--|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| Sphere4 | 1,000 | 928 µs | 17.4 µs | 37.2 µs | 1.55 µs | 0.26 µs | 2.02 µs | 1.19 µs | 219 µs |
| Sphere4 | 10,000 | 11.4 ms | 437 µs | 342 µs | 2.10 µs | 0.41 µs | 4.33 µs | 1.64 µs | 3.19 ms |
| Sphere4 | 100,000 | 143 ms | 5.58 ms | 3.59 ms | 2.69 µs | 0.60 µs | 10.2 µs | 2.28 µs | 32.9 ms |
| Aabb | 1,000 | 948 µs | 20.4 µs | 44.1 µs | 2.04 µs | 0.26 µs | 2.34 µs | 1.07 µs | 174 µs |
| Aabb | 10,000 | 11.8 ms | 464 µs | 432 µs | 2.60 µs | 0.38 µs | 4.86 µs | 1.76 µs | 2.71 ms |
| Aabb | 100,000 | 167 ms | 6.11 ms | 4.67 ms | 3.54 µs | 0.63 µs | 10.8 µs | 1.94 µs | 29.2 ms |
| Capsule | 1,000 | 1.69 ms | 39.2 µs | 56.1 µs | 1.97 µs | 0.33 µs | 2.33 µs | 1.03 µs | 433 µs |
| Capsule | 10,000 | 18.6 ms | 765 µs | 550 µs | 2.55 µs | 0.39 µs | 4.96 µs | 1.82 µs | 5.37 ms |
| Capsule | 100,000 | 247 ms | 9.78 ms | 6.05 ms | 3.28 µs | 0.60 µs | 12.9 µs | 2.61 µs | 65.0 ms |
| Triangle | 1,000 | 4.29 ms | 81.8 µs | 64.0 µs | 3.25 µs | 0.19 µs | 2.29 µs | 1.74 µs | 3.18 µs |
| Triangle | 10,000 | 55.0 ms | 1.43 ms | 1.10 ms | 3.88 µs | 0.33 µs | 4.88 µs | 2.15 µs | 27.5 µs |
| Triangle | 100,000 | 684 ms | 14.4 ms | 10.9 ms | 4.83 µs | 0.49 µs | 12.7 µs | 3.07 µs | 249 µs |

## Continuous integration

`.github/workflows/ci.yml` runs three jobs on every pull request: `.NET build and test` builds the solution, runs the xunit tests and packs the NuGet package, `.NET test on ARM64` runs the xunit tests on an ARM64 machine, and `Unity build and test` checks the `.meta` files and runs the EditMode tests of the sample project through GameCI.

## Footnote

### License

Provided "as is" under MIT License without warranty.

Copyright (c) Mehmet Akbulut

DynamicTree contains code ported from Box2D, also distributed under MIT License.

For third party license notices, see [THIRD-PARTY-NOTICES.md](https://github.com/mehmetakbulut/SpanStructures/blob/main/src/SpanStructures/THIRD-PARTY-NOTICES.md).

### AI Disclaimer

This was originally a collection of algorithms and data structures developed for a private codebase. Claude agents were used to extract to a standalone project, expand test suite, add support for non-spherical primitives, and polish for an open-source release.
