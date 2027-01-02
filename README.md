# Span Structures

Allocation-free bounding volume hierarchies over spheres and other primitives, in double precision, for .NET and Unity.

- Flat BVH: linear tree built in bulk with binned SAH. Refit, a degradation metric, and sphere, point, volume, closest-ray, any-hit ray, nearest, k-nearest and pair queries.
- Dynamic tree: AVL-balanced AABB tree with fattened proxies for incremental updates. Sphere, point, volume, closest-ray, any-hit ray, nearest, k-nearest and pair queries.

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
- The sample "Burst Job Tests" (Package Manager > Span Structures > Samples > Import) copies EditMode tests into `Assets/Samples`. They run the Burst jobs over spheres, `Aabb`, `Obb`, `Capsule`, `Triangle`, the shapes and ops with a vertex buffer, compare every result with the managed trees, and compile once the project has the Test Framework package.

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
- Jobs over `NativeFlatPrimitiveBvh<T, TOps>`: `FlatBvhBuildJob<T, TOps>`, `FlatBvhUpdateJob<T, TOps>` and `FlatBvhPairsJob<T, TOps>`, and the parallel queries `FlatBvhQuerySpheresJob<T, TOps>`, `FlatBvhQueryPointsJob<T, TOps>`, `FlatBvhRayCastJob<T, TOps>`, `FlatBvhRayCastAnyJob<T, TOps>`, `FlatBvhNearestJob<T, TOps>` and `FlatBvhNearestKJob<T, TOps>`.
- Jobs over `NativeDynamicPrimitiveTree<T, TOps>`: `DynamicTreeCreateJob<T, TOps>`, `DynamicTreeMoveJob<T, TOps>`, `DynamicTreeDestroyJob<T, TOps>` and `DynamicTreePairsJob<T, TOps>`, and the parallel queries `DynamicTreeQuerySpheresJob<T, TOps>`, `DynamicTreeQueryPointsJob<T, TOps>`, `DynamicTreeRayCastJob<T, TOps>`, `DynamicTreeRayCastAnyJob<T, TOps>`, `DynamicTreeNearestJob<T, TOps>` and `DynamicTreeNearestKJob<T, TOps>`.
- The same jobs over the sphere owners, named after them: `FlatSphereBvhBuildJob`, `FlatSphereBvhUpdateJob`, `FlatSphereBvhPairsJob`, `FlatSphereBvhQuerySpheresJob`, `FlatSphereBvhQueryPointsJob`, `FlatSphereBvhRayCastJob`, `FlatSphereBvhRayCastAnyJob`, `FlatSphereBvhNearestJob`, `FlatSphereBvhNearestKJob`, `DynamicSphereTreeCreateJob`, `DynamicSphereTreeMoveJob`, `DynamicSphereTreeDestroyJob`, `DynamicSphereTreeQuerySpheresJob`, `DynamicSphereTreeQueryPointsJob`, `DynamicSphereTreeRayCastJob`, `DynamicSphereTreeRayCastAnyJob`, `DynamicSphereTreeNearestJob`, `DynamicSphereTreeNearestKJob` and `DynamicSphereTreePairsJob`.
- Sphere and point queries write hits to a `NativeStream`, one foreach index per query. Closest-ray and nearest queries write one `BvhHit` per query, k-nearest queries K of them, any-hit rays one `bool`. All jobs use `FloatMode.Strict`, so their results equal the managed code's.

The containers' methods also work inside your own Burst jobs, with your own `IHitVisitor`, `IRayFilter` or `IVolumeQuery<T>`. Mark the container field `[ReadOnly]` for queries, so query jobs can run at the same time.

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
- Queries report input indices, or user data on a dynamic tree, to generic struct visitors (`IHitVisitor`, `IPairVisitor`) or to a span of `BvhHit`. Each caller maps them to its own payload. Ray casts take an optional `IRayFilter` and volume queries an `IVolumeQuery<T>`, also generic structs.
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
| `Obb` | `ObbOps` | 96 B | an oriented box with the rules of `Aabb`; created from a quaternion, two axes or an `Aabb`; axes written to the fields must be perpendicular and have length 1 |
| `Capsule` | `CapsuleOps` | 64 B | points within R of segment AB, padded to two double4s; A == B is a sphere; DynamicTree margins are relative to R |
| `Triangle` | `TriangleOps` | 72 B | two-sided, no interior: unsigned distance, contains no point, never overlaps another triangle; watertight closed rays; a zero normal is invalid |
| `Shape56` | `ShapeOps<Shape56, Shape56Layout>` | 56 B | a `Sphere4` or `Aabb` behind a type tag, for [mixed scenes](#mixed-scenes); `default` matches nothing |
| `Shape72` | `ShapeOps<Shape72, Shape72Layout>` | 72 B | the same, or a `Capsule` |
| `Shape80` | `ShapeOps<Shape80, Shape80Layout>` | 80 B | the same, or a `Triangle` |
| `Shape` | `ShapeOps<Shape, ShapeLayout>` | 104 B | the same, or an `Obb` |

Every primitive follows one rule, stated in full on `IPrimitiveOps<T>`:

- Each predicate follows from the signed distance `Distance` (negative inside): sphere overlap is `Distance < r`, point containment is `Distance < 0`, and a pair overlaps when one penetrates the other.
- Touching is not an overlap, but it is a ray hit: a tangent ray hits, a ray that starts on or inside a shape hits at 0, and a hit at exactly `maxT` counts.
- NaN or invalid primitives never match. Pair tests are symmetric.
- `QuerySphere`, `RayCastClosest`, `RayCastAny`, `Nearest` and `NearestK` widen node pruning by `FlatBvh.Slack` (1 + 2^-40), so a primitive whose exact distance rounds a few ulps below its box is still found and still competes for ties. `Nearest` and `NearestK` also widen it by 2^-40 of the magnitude of the coordinates, because a distance that is small next to the coordinates rounds at their scale. Primitives are compared exactly.

### Mixed scenes

A tree holds one primitive type. To keep several in one tree, store them as shapes. A shape holds one primitive and a `Type` that says which. Every shape in a tree takes the space of the largest primitive it has room for, so use the smallest one that holds your types:

| Shape | `Sphere4` | `Aabb` | `Capsule` | `Triangle` | `Obb` |
|:--|:-:|:-:|:-:|:-:|:-:|
| `Shape56` | ✓ | ✓ | | | |
| `Shape72` | ✓ | ✓ | ✓ | | |
| `Shape80` | ✓ | ✓ | ✓ | ✓ | |
| `Shape` | ✓ | ✓ | ✓ | ✓ | ✓ |

```csharp
var shapes = new Shape80[]
{
    new Sphere4(0, 0, 0, 1),                // each primitive converts to a shape
    new Aabb(0.5, -1, -1, 3, 1, 1),
    new Capsule(2, 0, 0, 6, 0, 0, 0.5),
    new Triangle(5, -1, -1, 5, 1, -1, 5, 0, 1),
};
var bvh = new FlatPrimitiveBvh<Shape80, ShapeOps<Shape80, Shape80Layout>>();
bvh.Build(shapes);

int hit = bvh.RayCastClosest(9, 0, -0.8, -1, 0, 0, maxT: 100, out double t); // 3, at t = 4
var pairs = new PrintPairs();
bvh.ForEachOverlappingPair(ref pairs);                                       // 0 1, 1 2 and 2 3
if (bvh.Get(hit).Type == ShapeType.Triangle) Use(bvh.Get(hit).Triangle);
```

- Each shape behaves like its primitive in the table above.
- Only the primitive specified by the `Type` field is valid: `shape.Sphere` when `Type` is `ShapeType.Sphere`.
- Creating a shape from a primitive sets `Type`: `new Shape80(sphere)` or `Shape80 s = sphere;`. A primitive the shape has no room for does not compile.
- `default(Shape80)` is empty: no query or pair reports it. Use it for an unused slot, so the other shapes keep their indices.
- Pairs are reported between any two shapes except two triangles. Two shapes overlap when one enters the other; touching is not enough.
- A triangle is a surface with no inside. It overlaps a sphere, axis-aligned box, oriented box or capsule that it enters. Two triangles never overlap, even when they cross.
- A flat box has no inside either: no triangle overlaps it, and no capsule with `R <= 0`.
- One tree of shapes answers queries 1.1 to 3.3 times faster than a tree per type, and more so the more types there are. It builds in about the same time. Refits take 1.2 to 2.7 times as long, and moves up to 1.9 times. See the [mixed scene benchmarks](tests/SpanStructures.Benchmarks/MixedScene.md).

For another set of types, or a shape that also carries an id, write your own struct and describe it with an `IShapeLayout<TShape>`. `ShapeOps<TShape, TLayout>` then supplies the geometry:

```csharp
[StructLayout(LayoutKind.Explicit, Size = 104)]
struct SphereOrObb
{
    [FieldOffset(0)] public ShapeType Type;
    [FieldOffset(4)] public int Id;
    [FieldOffset(8)] public Sphere4 Sphere;
    [FieldOffset(8)] public Obb Obb;
}

struct SphereOrObbLayout : IShapeLayout<SphereOrObb>
{
    public bool Has(ShapeType type) => type == ShapeType.Sphere || type == ShapeType.Obb;
    public ShapeType Type(in SphereOrObb shape) => shape.Type;
    public ref readonly Sphere4 Sphere(in SphereOrObb shape) => ref shape.Sphere;
    public ref readonly Obb Obb(in SphereOrObb shape) => ref shape.Obb;
    public ref readonly Aabb Aabb(in SphereOrObb shape) => ref AbsentPrimitive.Aabb; // types it has no room for
    public ref readonly Capsule Capsule(in SphereOrObb shape) => ref AbsentPrimitive.Capsule;
    public ref readonly Triangle Triangle(in SphereOrObb shape) => ref AbsentPrimitive.Triangle;
}
```

## Volume queries

`Query` finds the primitives in a volume such as a frustum or cylinder. The volume is a struct that implements `IVolumeQuery<T>` for the primitive type `T` of the tree:

- `MayOverlap(in Box3 nodeBox)` is the node test. False skips everything in that box.
- `Overlaps(in T item)` is the exact test of one primitive.

`Query` is on both trees, their owners and the native containers. It reports hits to an `IHitVisitor`, as `QuerySphere` does, and the visitor can stop it. The volume is passed by `ref`, so it can hold context.

The trees trust the two tests. If a volume breaks one of these rules, a query can miss primitives:

- `MayOverlap` is true for the box of every primitive that `Overlaps` accepts: its `Bounds` in a flat tree and its `FatBounds` in a dynamic tree.
- If `MayOverlap` is true for a box, it is true for every box that contains it.
- Both hold for the computed values. `Query` adds no slack, unlike `QuerySphere`. If the two tests can round differently, let `Overlaps` also require `MayOverlap` of the primitive's bounds.
- `Overlaps` is false for a primitive that is invalid or has a NaN field. A test that only rejects, such as `if (d < -r) return false;`, accepts NaN.
- `MayOverlap` does not return false because of a NaN. A node box can be unbounded, and 0 * infinity is NaN.

### Built-in volumes

- `FrustumVolume`: A truncated pyramid
- `ObbVolume`: A box in specified orientation
- `ConeVolume`: A solid cone with a flat base
- `PrimitiveVolume<T, TOps>`: A primitive of the tree's own type

```csharp
// A camera at the origin that looks along +X with +Z up: 60 degrees high, 16:9, from 0.1 to 100.
var frustum = FrustumVolume.Perspective(0, 0, 0, 1, 0, 0, 0, 0, 1, fovY: Math.PI / 3, aspect: 16.0 / 9, near: 0.1, far: 100);
// Or from six planes, for example those of Unity's GeometryUtility.CalculateFrustumPlanes.
frustum = new FrustumVolume(left, right, bottom, top, near, far);    // HalfSpace: N . p + D > 0 inside

var count = new CountVisitor();
bvh.Query(ref frustum, ref count);
```

`PrimitiveVolume<T, TOps>` follows the rules of the primitive type. Using a shape, it can work on any primitive:

```csharp
var volume = new PrimitiveVolume<Shape80, ShapeOps<Shape80, Shape80Layout>>(new Aabb(4, -2, -2, 8, 2, 2));
var count = new CountVisitor();
bvh.Query(ref volume, ref count);                                            // count.Count == 2
```

## SIMD

| Operation | Tree | Primitives | .NET 10 x86-64 | .NET 10 ARM64 | Burst x86-64 | Burst ARM64 |
|:--|:--|:--|:--|:--|:--|:--|
| Build and refit: bounds of primitives | flat | `Sphere4`, `Aabb`, `Capsule` | SIMD | SIMD | SIMD | SIMD |
| Build and refit: bounds of primitives | flat | `Obb`, `Triangle` | Partial | Partial | Partial | Partial |
| Build and refit: merging node boxes | flat | all | SIMD | SIMD | SIMD | SIMD |
| Insert, remove, reinsert: merging node boxes | dynamic | all | SIMD | SIMD | SIMD | SIMD |
| Move within the margin | dynamic | all | Scalar | Scalar | Scalar | Scalar |
| Closest ray: node test | both | all | SIMD | SIMD | SIMD | SIMD |
| Any-hit ray: node test | both | all | SIMD | SIMD | Partial | Scalar |
| Sphere query: node test | both | all | SIMD | SIMD | Partial | Partial |
| Point query: node test | both | all | SIMD | SIMD | Partial | Partial |
| Nearest and k-nearest: node test | flat | all | SIMD | SIMD | SIMD | SIMD |
| Pairs: node test | flat | `Aabb`, `Obb`, `Capsule` | SIMD | SIMD | SIMD | SIMD |
| Pairs: node test | flat | `Sphere4` | SIMD | SIMD | Partial | Partial |
| Exact tests on primitives, in every query | both | all | Scalar | Scalar | Scalar | Scalar |

- "Partial" means that some axes or steps stay scalar. Burst can still vectorize a few instructions in the rows marked "Scalar".
- A shape follows the primitive it holds, except that the node test of a triangle in pairs is scalar.
- The exact pair test of two `Obb` starts with a SIMD test of their bounds, which rejects most pairs.
- `Query` runs the node test of the caller's volume, so it is as vectorized as that code.
- .NET on x86-64 needs AVX2 and is scalar without it. Rays parallel to an axis plane use the scalar node test everywhere.
- The Burst columns come from the machine code of Burst 1.8.31 for AVX2 and ARMv8-A. Its SSE2 code has narrower vectors and leaves more of the partial rows scalar. Another version can choose differently.
- Unity code outside Burst (Mono, IL2CPP) as well as the netstandard2.1 library use the scalar code.

## Benchmarks

`tests/SpanStructures.Benchmarks` measures flat build, set and refit, dynamic proxy moves, sphere, point, closest-ray, any-hit ray, nearest and k-nearest queries, and overlapping pairs, for each primitive at 1,000, 10,000 and 100,000 items.

```bash
dotnet run -c Release -f net10.0 --project tests/SpanStructures.Benchmarks -- --filter '*'
dotnet run -c Release -f net10.0 --project tests/SpanStructures.Benchmarks -- --filter '*Sphere4*' --job short
dotnet run -c Release -f net10.0 --project tests/SpanStructures.Benchmarks -- --filter '*' --runtimes net10.0 mono80
```

### Results

BenchmarkDotNet 0.15.8, 3 warm-up and 10 measured iterations of 100 ms, on a 4-vCPU Intel Xeon cloud VM at 2.30 GHz (Ubuntu 24.04).

.NET 10.0.11, CoreCLR with AVX2:

| Primitive | N | Flat build | Flat set + refit | Dynamic move | Sphere query | Point query | Closest ray | Nearest | Pairs |
|:--|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| Sphere4 | 1,000 | 260 µs | 5.08 µs | 6.37 µs | 0.52 µs | 0.08 µs | 0.38 µs | 0.31 µs | 70.8 µs |
| Sphere4 | 10,000 | 3.47 ms | 71.0 µs | 70.0 µs | 0.78 µs | 0.13 µs | 0.89 µs | 0.44 µs | 1.05 ms |
| Sphere4 | 100,000 | 45.3 ms | 1.43 ms | 836 µs | 1.58 µs | 0.25 µs | 2.34 µs | 0.76 µs | 13.1 ms |
| Aabb | 1,000 | 251 µs | 7.41 µs | 5.05 µs | 0.85 µs | 0.09 µs | 0.40 µs | 0.39 µs | 33.1 µs |
| Aabb | 10,000 | 3.55 ms | 83.2 µs | 80.8 µs | 1.17 µs | 0.14 µs | 0.89 µs | 0.51 µs | 872 µs |
| Aabb | 100,000 | 48.4 ms | 1.36 ms | 1.02 ms | 1.74 µs | 0.29 µs | 2.19 µs | 0.83 µs | 11.1 ms |
| Capsule | 1,000 | 254 µs | 7.18 µs | 7.82 µs | 0.77 µs | 0.09 µs | 0.44 µs | 0.38 µs | 90.0 µs |
| Capsule | 10,000 | 3.45 ms | 84.6 µs | 176 µs | 1.07 µs | 0.15 µs | 1.04 µs | 0.52 µs | 1.39 ms |
| Capsule | 100,000 | 46.2 ms | 1.99 ms | 2.49 ms | 1.64 µs | 0.29 µs | 3.50 µs | 0.84 µs | 15.7 ms |
| Triangle | 1,000 | 260 µs | 11.4 µs | 17.1 µs | 1.27 µs | 0.07 µs | 0.48 µs | 0.53 µs | 0.28 µs |
| Triangle | 10,000 | 3.60 ms | 165 µs | 176 µs | 1.69 µs | 0.14 µs | 1.12 µs | 0.66 µs | 2.68 µs |
| Triangle | 100,000 | 49.0 ms | 2.31 ms | 3.13 ms | 2.47 µs | 0.21 µs | 3.28 µs | 0.99 µs | 26.2 µs |
| Obb | 1,000 | 265 µs | 12.5 µs | 15.2 µs | 1.23 µs | 0.12 µs | 0.50 µs | 0.50 µs | 93.8 µs |
| Obb | 10,000 | 3.55 ms | 236 µs | 153 µs | 1.62 µs | 0.18 µs | 1.09 µs | 0.64 µs | 1.61 ms |
| Obb | 100,000 | 46.8 ms | 2.55 ms | 2.15 ms | 2.13 µs | 0.32 µs | 2.92 µs | 0.99 µs | 19.9 ms |

.NET 8.0.30, Mono:

| Primitive | N | Flat build | Flat set + refit | Dynamic move | Sphere query | Point query | Closest ray | Nearest | Pairs |
|:--|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| Sphere4 | 1,000 | 650 µs | 13.9 µs | 41.2 µs | 1.13 µs | 0.18 µs | 1.73 µs | 0.77 µs | 155 µs |
| Sphere4 | 10,000 | 7.59 ms | 342 µs | 414 µs | 1.52 µs | 0.28 µs | 3.78 µs | 1.01 µs | 2.27 ms |
| Sphere4 | 100,000 | 87.9 ms | 4.70 ms | 4.49 ms | 2.16 µs | 0.43 µs | 8.67 µs | 1.39 µs | 26.8 ms |
| Aabb | 1,000 | 603 µs | 13.7 µs | 39.4 µs | 1.51 µs | 0.19 µs | 1.99 µs | 0.90 µs | 118 µs |
| Aabb | 10,000 | 7.58 ms | 331 µs | 408 µs | 1.95 µs | 0.29 µs | 4.10 µs | 1.14 µs | 1.83 ms |
| Aabb | 100,000 | 89.0 ms | 4.32 ms | 4.67 ms | 2.67 µs | 0.45 µs | 8.83 µs | 1.54 µs | 21.9 ms |
| Capsule | 1,000 | 632 µs | 23.4 µs | 46.4 µs | 1.45 µs | 0.21 µs | 1.88 µs | 0.89 µs | 313 µs |
| Capsule | 10,000 | 7.56 ms | 563 µs | 482 µs | 1.89 µs | 0.29 µs | 4.11 µs | 1.14 µs | 4.40 ms |
| Capsule | 100,000 | 90.6 ms | 7.39 ms | 6.02 ms | 2.57 µs | 0.47 µs | 10.5 µs | 1.52 µs | 52.3 ms |
| Triangle | 1,000 | 680 µs | 37.8 µs | 56.5 µs | 2.31 µs | 0.13 µs | 1.88 µs | 1.19 µs | 1.51 µs |
| Triangle | 10,000 | 8.12 ms | 888 µs | 864 µs | 3.00 µs | 0.23 µs | 4.09 µs | 1.38 µs | 14.6 µs |
| Triangle | 100,000 | 98.6 ms | 11.7 ms | 9.58 ms | 3.93 µs | 0.33 µs | 11.1 µs | 1.86 µs | 145 µs |
| Obb | 1,000 | 632 µs | 29.1 µs | 43.8 µs | 2.22 µs | 0.24 µs | 2.29 µs | 1.09 µs | 271 µs |
| Obb | 10,000 | 7.75 ms | 509 µs | 449 µs | 2.80 µs | 0.32 µs | 4.69 µs | 1.36 µs | 3.84 ms |
| Obb | 100,000 | 92.2 ms | 7.32 ms | 5.02 ms | 3.63 µs | 0.49 µs | 10.2 µs | 1.77 µs | 47.9 ms |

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
