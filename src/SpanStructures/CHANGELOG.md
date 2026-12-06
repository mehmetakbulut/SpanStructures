# Changelog

## [Unreleased]

- `FlatBvh<T, TOps>`, `DynamicTree<T, TOps>`, `FlatPrimitiveBvh<T, TOps>` and `DynamicPrimitiveTree<T, TOps>` index any primitive whose geometry implements `IPrimitiveOps<T>`. `SphereOps` implements it for `Sphere4`.
- The sphere API is unchanged and sphere trees and results are bit-identical; `FlatSphereBvh` and `DynamicSphereTree` derive from the generic owners.
- `Aabb` primitive with `AabbOps`: open overlap and containment, closed rays, signed distance.
- `Capsule` primitive with `CapsuleOps`: sphere conventions, bit-identical to `Sphere4` when A == B, bitwise symmetric pair test.
- `Triangle` primitive with `TriangleOps`: watertight two-sided rays, unsigned distance, no containment and no pairs.
- Requires Unity 6000.3 instead of 6000.6.
- The package `io.akbulut.span-structures.samples` is gone. Its tests are now the package sample "Burst Job Tests", which is also the Unity project `Samples~` that runs them.
- `RayQuery` carries a ray with its inverse direction. `FlatBvh.Slack` widens sphere-query, ray and nearest-neighbor pruning so rounding cannot drop a tie.
- `SpanStructures.Unity`: `NativeFlatPrimitiveBvh<T, TOps>`, `NativeDynamicPrimitiveTree<T, TOps>` and generic versions of every job, for any primitive and for ops with context. `NativeFlatSphereBvh` and `NativeDynamicSphereTree` now wrap them; their results are unchanged.
- `SpanStructures.Unity`: `DynamicSphereTreeCreateJob`, `DynamicSphereTreeMoveJob` and `DynamicSphereTreeDestroyJob`, `RayCastClosest` overloads that take a `RayQuery`, `BvhRay.ToRayQuery`, `SahCost` on the flat trees and `Reinserts` on the dynamic trees.

## [0.1.0] - 2026-12-04

- First release: `FlatBvh`, `DynamicTree`, `FlatSphereBvh`, `DynamicSphereTree` and the shared primitives.
- Optional Unity assembly `SpanStructures.Unity`: `NativeFlatSphereBvh`, `NativeDynamicSphereTree` and Burst jobs for building, updating and querying them.
- Burst smoke test as example usage of `SpanStructures.Unity` in the separate package `io.akbulut.span-structures.samples`.
