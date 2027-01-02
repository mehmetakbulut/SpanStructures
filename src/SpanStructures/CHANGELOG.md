# Changelog

## [Unreleased]

- Changed: flat builds call the ops once per primitive and sort 80-byte `FlatBvhBuildItem`s instead. Trees are unchanged. `FlatBvh.Build` and `FlatBvh<T, TOps>.Build` take a span of them as scratch memory; the owners and native containers supply their own. Builds of `Obb`, `Triangle` and mixed scenes are faster.
- Removed: `IPrimitiveOps<T>.Center`, which only the build used.
- Added: `FlatMixedBvh` and `DynamicMixedTree`, trees over any mix of `Sphere4`, `Aabb`, `Capsule`, `Triangle` and `Obb`. Each type keeps its own packed array, and the flat tree reports a `PrimitiveId`, a type and an index. Pairs are tested between any two types; a triangle overlaps a sphere, axis-aligned box, oriented box or capsule that it enters, and never another triangle.
- Added: `QueryOverlaps` on the mixed trees: visits what overlaps a primitive of any type. `IMixedVolumeQuery` is the volume of their `Query`; `FrustumVolume`, `ObbVolume` and `ConeVolume` implement it.
- Added: `NativeFlatMixedBvh` and `NativeDynamicMixedTree`, and Burst jobs named after the trees.
- Added: `Capsule.Overlaps(in Aabb)`, `Triangle.Overlaps(in Aabb)`, `Triangle.Overlaps(in Capsule)`, `Obb.Overlaps(in Aabb)`, `Obb.Overlaps(in Capsule)` and `Obb.Overlaps(in Triangle)`, the pair tests of two types.
- Fixed: a `Sphere4` with a NaN field, or with an infinite radius at relative margin 0, no longer hides other proxies from `DynamicTree` queries, and the infinite sphere is found. `SphereOps.FatBounds` returns `Box3.Empty` instead of a box with a NaN.
- Fixed: an `Aabb` with a bound at infinity and a relative margin no longer hides other proxies from `DynamicTree` queries. The same holds for boxes and triangles with an infinite `marginAbsolute`. `AabbOps.FatBounds` and `TriangleOps.FatBounds` leave a bound as it is where the margin would turn it into NaN.
- Changed: `SphereOps.Bounds` returns `Box3.Empty` instead of a box with a NaN, as the other primitives do. `MoveProxy` to a NaN sphere no longer reinserts it and returns false.
- On .NET 10 with AVX2 (x86-64) and NEON (arm64), `Box3.Union`, `Encapsulate`, `ContainsPoint`, `DistanceSq` and `RayEnter`, and `Grow` and `MayOverlap` of `AabbOps` and `CapsuleOps`, use vector instructions. Builds, refits, reinsertions, queries and pairs are faster.
- In Burst code on x64 and ARM64, the same methods except `Box3.Union`, which Burst already vectorized, are free of branches, and Burst vectorizes all or part of most of them. Builds, sphere, ray and nearest queries, and pairs are faster. The assembly `SpanStructures` now references the engine modules in Unity.
- `TriangleOps` builds flat trees faster on Mono: the centroid calls `Math.Min` and `Math.Max` only when rounding moves it outside the vertices, and `Grow` only where a box grows (netstandard2.1 and Unity builds).
- `Triangle.Ray` checks validity only for hits.
- `RayCastAny` on every tree and owner: whether a ray hits anything within `maxT`, for example for line of sight. It stops at the first hit it meets.
- `IRayFilter`: overloads of `RayCastClosest` and `RayCastAny` that ask a struct which hits count, by index and distance.
- Burst jobs `FlatBvhRayCastAnyJob<T, TOps>`, `DynamicTreeRayCastAnyJob<T, TOps>`, `FlatSphereBvhRayCastAnyJob` and `DynamicSphereTreeRayCastAnyJob`.
- `Query` on every tree, owner and native container: visits the primitives in a volume the caller defines with `IVolumeQuery<T>`, a node test and an exact test. It reports to an `IHitVisitor` and works inside Burst jobs.
- `PrimitiveVolume<T, TOps>`: a ready-made volume for `Query` that is a primitive of the tree's own type, tested with the pair tests of its ops.
- `FrustumVolume`: a ready-made volume `Query`. Use `FrustumVolume.Perspective` to build one from a camera's parameters.
- `ObbVolume`: a ready-made volume `Query`. A box in specified orientation, from two axes, a quaternion or an `Aabb`.
- Added: `Obb` primitive with `ObbOps`, a box in specified orientation (96 bytes), from a quaternion, two axes or an `Aabb`.
- On .NET 10 with AVX2 and NEON, and in Burst code on x64 and ARM64, `Grow` and `MayOverlap` of `ObbOps` and the bounds test at the start of `Obb.Overlaps(in Obb)` use vector instructions, with the same results.
- Added: `ObbVolume` has a constructor that takes an `Obb`.
- Added: `FrustumVolume`, `ObbVolume` and `ConeVolume` also work on trees of `Obb`.
- Fixed: `ObbVolume.FromRotation` with a quaternion whose squared length overflows reports nothing instead of using no rotation.
- Fixed: a turned `ObbVolume` with a negative half extent reports nothing, and a flat one reports every `Aabb` with infinite bounds that it enters.
- `ConeVolume`: a ready-made volume `Query`. A solid cone with a flat base, from an apex, a direction, a height and a half angle.
- `NearestK` on `FlatBvh<T, TOps>`, its owners and the native containers: the k primitives nearest to a point, nearest first, written to a `Span<BvhHit>` whose length is k. An optional `maxDistance` limits the search, for example the 5 closest within 30 m. Equally far primitives are taken and ordered by input index.
- `Nearest` has an overload with `maxDistance`: the nearest primitive within that distance, or -1.
- Burst jobs `FlatBvhNearestKJob<T, TOps>` and `FlatSphereBvhNearestKJob`.
- Fixed: `Nearest` no longer skips a primitive that ties with the nearest when the distance is small next to the coordinates, such as a point on a surface far from the origin. Node pruning is also widened by 2^-40 of the magnitude of the coordinates.
- Changed: `BvhHit` moved from the assembly `SpanStructures.Unity` to `SpanStructures`, so the NuGet package has it too. Its namespace and layout are unchanged.
- `Nearest`, with and without `maxDistance`, and `NearestK` on `DynamicTree<T, TOps>`.
- `ForEachOverlappingPair` on `DynamicTree<T, TOps>`: every pair of proxies whose primitives overlap. Reports the same pairs as flat tree.
- Burst jobs `DynamicTreeNearestJob<T, TOps>`, `DynamicTreeNearestKJob<T, TOps>` and `DynamicTreePairsJob<T, TOps>`, and `DynamicSphereTreeNearestJob`, `DynamicSphereTreeNearestKJob` and `DynamicSphereTreePairsJob`.

## [0.1.0] - 2026-12-24

- `FlatBvh<T, TOps>` and `DynamicTree<T, TOps>` over any primitive whose geometry implements `IPrimitiveOps<T>`, and their array-backed owners `FlatPrimitiveBvh<T, TOps>` and `DynamicPrimitiveTree<T, TOps>`.
- `Sphere4` primitive with `SphereOps`, and its array-backed owners `FlatSphereBvh` and `DynamicSphereTree`.
- `Aabb` primitive with `AabbOps`: open overlap and containment, closed rays, signed distance.
- `Capsule` primitive with `CapsuleOps`: sphere conventions, bit-identical to `Sphere4` when A == B, bitwise symmetric pair test.
- `Triangle` primitive with `TriangleOps`: watertight two-sided rays, unsigned distance, no containment and no pairs.
- `RayQuery` carries a ray with its inverse direction. `FlatBvh.Slack` widens sphere-query, ray and nearest-neighbor pruning so rounding cannot drop a tie.
- Unity assembly `SpanStructures.Unity`: `NativeFlatPrimitiveBvh<T, TOps>` and `NativeDynamicPrimitiveTree<T, TOps>` for any primitive and for ops with context, the sphere owners `NativeFlatSphereBvh` and `NativeDynamicSphereTree`, and Burst jobs for building, updating, editing and querying them.
- Package sample "Burst Job Tests": EditMode tests that compare the Burst jobs with the managed trees.
- Requires Unity 6000.7.
