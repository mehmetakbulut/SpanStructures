# Mixed scene benchmarks

A mixed scene holds spheres, boxes, capsules and triangles. `MixedSceneBenchmarks` compares two ways to store it:

- **One `Shape` tree** holds all the primitives.
- **A tree per type** uses four trees, one each for `Sphere4`, `Aabb`, `Capsule` and `Triangle`.

The scene has N primitives. The type of each one is random.

Both sides must find the same results. The setup compares their hit counts, pair counts and total distances.

**Queries.** With a tree per type, every query runs on all four trees. A closest ray only searches each tree as far as the closest hit so far.

**Pairs.** With a tree per type, each tree only knows its own type. It finds the pairs of that type. To find pairs of two types, you take each shape from one tree and query another tree with it:

- Each sphere queries the box, capsule and triangle trees.
- Each capsule queries the box and triangle trees.
- Each box queries the triangle tree.

One `Shape` tree holds every type, so each shape only searches that tree.

Sphere and point queries are centred on primitives. Rays and nearest queries start anywhere in the scene.

```bash
dotnet run -c Release -f net10.0 --project tests/SpanStructures.Benchmarks -- --filter '*MixedScene*' --runtimes net10.0 mono80
```

## Results

One `Shape` tree is faster for queries and pairs. A tree per type is faster to build and update.

- **Queries** are 1.3 to 4 times faster on one `Shape` tree. It searches one tree instead of four.
- **Pairs** are 1.3 to 2 times faster on one `Shape` tree. Each shape searches one tree instead of up to four. The exception is 1,000 primitives on CoreCLR, where there is no difference.
- **Flat build** is 1.5 to 2.3 times slower on one `Shape` tree, and **flat set + refit** is 1.2 to 2.6 times slower. `ShapeOps` checks the type of every primitive. A `Shape` is also larger than most of the primitives.
- **Dynamic move** is 1.5 to 1.7 times slower on one `Shape` tree on CoreCLR. On Mono it is up to 1.15 times slower.

Two triangles are never a pair. The `Shape` tree still visits neighbouring triangles and rejects them. A `Triangle` tree skips them.

These results are from before `Shape` could hold an `Obb`, when it had 80 bytes. It now has 104. On CoreCLR with 10,000 and 100,000 primitives, that makes one `Shape` tree up to 13% slower relative to a tree per type. It is still faster for queries and pairs. Mono was not measured again. The scene has no `Obb`.

BenchmarkDotNet 0.15.8, 5 warm-up and 15 measured iterations, on a 4-vCPU Intel Xeon cloud VM at 2.10 GHz (Ubuntu 24.04).

Ratio is the time of one `Shape` tree divided by the time of the tree per type. Below 1, the `Shape` tree is faster. Above 1, it is slower. A ratio within 10% of 1 means no difference.

.NET 10.0.16, CoreCLR with AVX2:

| Operation | N | One `Shape` tree | Tree per type | Ratio |
|:--|--:|--:|--:|--:|
| Flat build | 1,000 | 599 µs | 257 µs | 2.33 |
| Flat build | 10,000 | 8.26 ms | 3.98 ms | 2.07 |
| Flat build | 100,000 | 110 ms | 47.6 ms | 2.31 |
| Flat set + refit | 1,000 | 9.96 µs | 7.56 µs | 1.32 |
| Flat set + refit | 10,000 | 215 µs | 83.2 µs | 2.59 |
| Flat set + refit | 100,000 | 3.10 ms | 1.60 ms | 1.93 |
| Dynamic move | 1,000 | 13.1 µs | 8.70 µs | 1.50 |
| Dynamic move | 10,000 | 172 µs | 102 µs | 1.69 |
| Dynamic move | 100,000 | 1.97 ms | 1.35 ms | 1.46 |
| Sphere query | 1,000 | 1.12 µs | 1.42 µs | 0.79 |
| Sphere query | 10,000 | 1.40 µs | 2.00 µs | 0.70 |
| Sphere query | 100,000 | 1.90 µs | 3.30 µs | 0.58 |
| Point query | 1,000 | 0.12 µs | 0.19 µs | 0.64 |
| Point query | 10,000 | 0.18 µs | 0.40 µs | 0.44 |
| Point query | 100,000 | 0.30 µs | 0.78 µs | 0.39 |
| Closest ray | 1,000 | 0.46 µs | 0.99 µs | 0.46 |
| Closest ray | 10,000 | 1.00 µs | 2.29 µs | 0.44 |
| Closest ray | 100,000 | 2.69 µs | 6.10 µs | 0.44 |
| Nearest | 1,000 | 0.45 µs | 1.26 µs | 0.36 |
| Nearest | 10,000 | 0.57 µs | 1.81 µs | 0.31 |
| Nearest | 100,000 | 0.89 µs | 3.08 µs | 0.29 |
| Pairs | 1,000 | 175 µs | 161 µs | 1.09 |
| Pairs | 10,000 | 2.42 ms | 3.41 ms | 0.71 |
| Pairs | 100,000 | 27.9 ms | 56.5 ms | 0.49 |

.NET 8.0.34, Mono:

| Operation | N | One `Shape` tree | Tree per type | Ratio |
|:--|--:|--:|--:|--:|
| Flat build | 1,000 | 1.31 ms | 860 µs | 1.52 |
| Flat build | 10,000 | 16.9 ms | 10.5 ms | 1.61 |
| Flat build | 100,000 | 214 ms | 126 ms | 1.70 |
| Flat set + refit | 1,000 | 27.4 µs | 21.2 µs | 1.29 |
| Flat set + refit | 10,000 | 641 µs | 505 µs | 1.27 |
| Flat set + refit | 100,000 | 7.29 ms | 6.08 ms | 1.20 |
| Dynamic move | 1,000 | 46.9 µs | 43.3 µs | 1.08 |
| Dynamic move | 10,000 | 556 µs | 493 µs | 1.13 |
| Dynamic move | 100,000 | 5.91 ms | 5.13 ms | 1.15 |
| Sphere query | 1,000 | 1.87 µs | 2.82 µs | 0.66 |
| Sphere query | 10,000 | 2.31 µs | 3.86 µs | 0.60 |
| Sphere query | 100,000 | 3.02 µs | 5.55 µs | 0.54 |
| Point query | 1,000 | 0.19 µs | 0.47 µs | 0.42 |
| Point query | 10,000 | 0.29 µs | 0.78 µs | 0.37 |
| Point query | 100,000 | 0.44 µs | 1.25 µs | 0.35 |
| Closest ray | 1,000 | 1.85 µs | 4.82 µs | 0.38 |
| Closest ray | 10,000 | 3.81 µs | 10.2 µs | 0.37 |
| Closest ray | 100,000 | 8.66 µs | 22.5 µs | 0.38 |
| Nearest | 1,000 | 0.92 µs | 3.34 µs | 0.28 |
| Nearest | 10,000 | 1.15 µs | 4.34 µs | 0.26 |
| Nearest | 100,000 | 1.50 µs | 6.02 µs | 0.25 |
| Pairs | 1,000 | 343 µs | 445 µs | 0.77 |
| Pairs | 10,000 | 4.66 ms | 6.89 ms | 0.68 |
| Pairs | 100,000 | 53.9 ms | 98.6 ms | 0.55 |

## Spheres as `Shape`

This test has no mixing. It stores the same spheres as `Shape` and as `Sphere4`. It shows the cost of the type check and the larger struct.

Each cell is the `Shape` time divided by the `Sphere4` time:

| Runtime | N | Flat build | Flat set + refit | Dynamic move | Sphere query | Point query | Closest ray | Nearest | Pairs |
|:--|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| CoreCLR | 1,000 | 1.35 | 2.16 | 1.34 | 1.16 | 1.20 | 1.03 | 1.15 | 1.42 |
| CoreCLR | 10,000 | 1.29 | 1.57 | 1.48 | 1.10 | 1.12 | 1.01 | 1.10 | 1.17 |
| CoreCLR | 100,000 | 1.32 | 1.88 | 1.61 | 1.13 | 1.26 | 0.99 | 1.09 | 1.25 |
| Mono | 1,000 | 1.18 | 1.47 | 1.10 | 1.03 | 1.01 | 1.01 | 1.07 | 1.27 |
| Mono | 10,000 | 1.22 | 1.23 | 1.14 | 1.04 | 0.95 | 1.01 | 1.00 | 1.15 |
| Mono | 100,000 | 1.19 | 1.20 | 1.16 | 1.01 | 0.95 | 1.01 | 1.03 | 1.25 |

- Queries cost the same on Mono. On CoreCLR they take up to 1.3 times as long.
- Builds, refits, moves and pairs are 1.1 to 2.2 times slower with `Shape`.

If a scene has only one type, use a tree of that type.

```bash
dotnet run -c Release -f net10.0 --project tests/SpanStructures.Benchmarks -- --filter '*Sphere4,*' '*<Shape,*' --runtimes net10.0 mono80
```
