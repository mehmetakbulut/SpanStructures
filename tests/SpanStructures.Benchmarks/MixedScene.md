# Mixed scene benchmarks

`MixedSceneBenchmarks` compares two ways to store a scene with several primitive types:

- **One mixed tree:** `FlatMixedBvh` or `DynamicMixedTree` holds all the primitives.
- **A tree per type:** one `FlatPrimitiveBvh` or `DynamicPrimitiveTree` for each type.

There are three scenes. Each has N primitives, and the type of each one is random:

- sphere, box
- sphere, box, capsule, triangle
- sphere, box, capsule, and one `Obb` in 50

Both ways must find the same results. The setup compares their hit counts, pair counts and total distances.

**Queries.** With a tree per type, every query runs on all the trees. A closest ray or nearest query only searches each tree as far as the best result so far.

**Pairs.** With a tree per type, each tree only knows its own type. It finds the pairs of that type. To find pairs of two types, you take each primitive from one tree and query another tree with it:

- Each sphere queries all the other trees.
- Each capsule queries the box and triangle trees.
- Each box queries the triangle tree.
- Each `Obb` queries the box and capsule trees.

One mixed tree holds every type, so each primitive only searches that tree.

Sphere and point queries are centred on primitives. Rays and nearest queries start anywhere in the scene.

```bash
dotnet run -c Release -f net10.0 --project tests/SpanStructures.Benchmarks -- --filter '*MixedScene*' --runtimes net10.0 mono80 --iterationTime 100 --warmupCount 3 --iterationCount 10
```

## Results

BenchmarkDotNet 0.15.8, 3 warm-up and 10 measured iterations of 100 ms, on a 4-vCPU Intel Xeon cloud VM at 2.30 GHz (Ubuntu 24.04). CoreCLR is .NET 10.0.11 with AVX2, and Mono is .NET 8.0.30. Everything except set + refit, closest ray and nearest was measured twice, and the tables show the run with the smaller standard deviation.

Each cell is the time of the mixed tree divided by the time of the tree per type. Below 1, the mixed tree is faster. A ratio within 10% of 1 means no clear difference.

- **Queries** are 1.1 to 1.7 times faster on the mixed tree with two types, and 1.2 to 2.9 times faster with four. Rays and nearest queries gain the most.
- **Pairs** are 1.2 to 1.8 times faster with four types from 10,000 primitives. With two types there is little difference, and with 1,000 primitives the mixed tree can take up to 1.8 times as long on CoreCLR.
- **Flat build** takes up to 1.2 times as long.
- **Flat set + refit** takes up to 1.3 times as long.
- **Dynamic move** takes up to 1.5 times as long on CoreCLR, and is 1.2 to 1.7 times faster on Mono.

Two triangles are never a pair. A mixed tree still visits neighbouring triangles and rejects them. A `Triangle` tree skips them.

CoreCLR:

| Scene | N | Flat build | Flat set + refit | Dynamic move | Sphere query | Point query | Closest ray | Nearest | Pairs |
|:--|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| sphere, box | 1,000 | 1.08 | 0.44 | 1.10 | 0.92 | 0.85 | 0.65 | 0.64 | 1.79 |
| sphere, box | 10,000 | 1.08 | 0.92 | 1.02 | 0.93 | 0.75 | 0.66 | 0.62 | 1.08 |
| sphere, box | 100,000 | 1.08 | 1.04 | 1.22 | 0.90 | 0.77 | 0.65 | 0.64 | 0.93 |
| sphere, box, capsule, triangle | 1,000 | 1.20 | 0.91 | 0.95 | 0.77 | 0.63 | 0.44 | 0.44 | 1.27 |
| sphere, box, capsule, triangle | 10,000 | 1.13 | 0.82 | 1.53 | 0.68 | 0.43 | 0.42 | 0.39 | 0.73 |
| sphere, box, capsule, triangle | 100,000 | 1.14 | 1.24 | 1.25 | 0.63 | 0.38 | 0.41 | 0.37 | 0.56 |
| sphere, box, capsule, 2% `Obb` | 1,000 | 1.20 | 0.87 | 1.03 | 0.83 | 0.61 | 0.47 | 0.45 | 1.03 |
| sphere, box, capsule, 2% `Obb` | 10,000 | 1.10 | 1.01 | 1.52 | 0.77 | 0.53 | 0.48 | 0.40 | 0.73 |
| sphere, box, capsule, 2% `Obb` | 100,000 | 1.11 | 1.27 | 1.25 | 0.65 | 0.43 | 0.45 | 0.40 | 0.55 |

Mono:

| Scene | N | Flat build | Flat set + refit | Dynamic move | Sphere query | Point query | Closest ray | Nearest | Pairs |
|:--|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| sphere, box | 1,000 | 1.08 | 1.24 | 0.58 | 0.85 | 0.74 | 0.62 | 0.64 | 1.16 |
| sphere, box | 10,000 | 1.05 | 1.19 | 0.59 | 0.83 | 0.61 | 0.61 | 0.62 | 0.92 |
| sphere, box | 100,000 | 1.06 | 1.22 | 0.61 | 0.82 | 0.63 | 0.58 | 0.65 | 0.85 |
| sphere, box, capsule, triangle | 1,000 | 1.14 | 1.17 | 0.66 | 0.68 | 0.41 | 0.39 | 0.40 | 0.86 |
| sphere, box, capsule, triangle | 10,000 | 1.08 | 1.06 | 0.78 | 0.61 | 0.40 | 0.37 | 0.38 | 0.74 |
| sphere, box, capsule, triangle | 100,000 | 1.10 | 1.00 | 0.86 | 0.59 | 0.39 | 0.40 | 0.35 | 0.63 |
| sphere, box, capsule, 2% `Obb` | 1,000 | 1.14 | 1.29 | 0.60 | 0.71 | 0.49 | 0.42 | 0.42 | 0.85 |
| sphere, box, capsule, 2% `Obb` | 10,000 | 1.09 | 1.25 | 0.67 | 0.65 | 0.41 | 0.40 | 0.40 | 0.78 |
| sphere, box, capsule, 2% `Obb` | 100,000 | 1.08 | 1.15 | 0.75 | 0.60 | 0.42 | 0.41 | 0.40 | 0.67 |
