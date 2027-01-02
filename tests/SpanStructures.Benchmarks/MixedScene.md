# Mixed scene benchmarks

`MixedSceneBenchmarks` compares three ways to store a scene with several primitive types:

- **One tree of the fitted shape** holds all the primitives in the smallest shape that has room for them.
- **One tree of `Shape`** holds them in the 104-byte shape that has room for every type.
- **A tree per type** uses one tree for each type.

There are three scenes. Each has N primitives, and the type of each one is random:

| Scene | Fitted shape |
|:--|:--|
| sphere, box | `Shape56` |
| sphere, box, capsule | `Shape72` |
| sphere, box, capsule, triangle | `Shape80` |

All three ways must find the same results. The setup compares their hit counts, pair counts and total distances.

**Queries.** With a tree per type, every query runs on all the trees. A closest ray or nearest query only searches each tree as far as the best result so far.

**Pairs.** With a tree per type, each tree only knows its own type. It finds the pairs of that type. To find pairs of two types, you take each shape from one tree and query another tree with it:

- Each sphere queries the box, capsule and triangle trees.
- Each capsule queries the box and triangle trees.
- Each box queries the triangle tree.

One tree of shapes holds every type, so each shape only searches that tree.

Sphere and point queries are centred on primitives. Rays and nearest queries start anywhere in the scene.

```bash
dotnet run -c Release -f net10.0 --project tests/SpanStructures.Benchmarks -- --filter '*MixedScene*' --runtimes net10.0 mono80 --iterationTime 100 --warmupCount 3 --iterationCount 10
```

## Results

BenchmarkDotNet 0.15.8, 3 warm-up and 10 measured iterations of 100 ms, on a 4-vCPU Intel Xeon cloud VM at 2.30 GHz (Ubuntu 24.04). CoreCLR is .NET 10.0.11 with AVX2, and Mono is .NET 8.0.30. Groups with a standard deviation above 10% were measured again, and the tables show the second run.

A ratio within 10% of 1 means no clear difference.

### One tree of the fitted shape, or a tree per type

Each cell is the time of one tree of the fitted shape divided by the time of the tree per type. Below 1, one tree is faster.

- **Queries** are 1.1 to 1.7 times faster on one tree with two types, and 1.4 to 3.3 times faster with four.
- **Pairs** are 1.1 to 2.2 times faster on one tree from 10,000 primitives. With 1,000 there is little difference, and with two types one tree can be slower.
- **Flat build** takes about the same time, at most 1.2 times as long.
- **Flat set + refit** takes 1.4 to 2.7 times as long on one tree on CoreCLR, and 1.2 to 1.4 times on Mono.
- **Dynamic move** takes up to 1.9 times as long on one tree on CoreCLR, and 1.1 to 1.3 times on Mono.

Two triangles are never a pair. A tree of shapes still visits neighbouring triangles and rejects them. A `Triangle` tree skips them.

CoreCLR:

| Scene | N | Flat build | Flat set + refit | Dynamic move | Sphere query | Point query | Closest ray | Nearest | Pairs |
|:--|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| sphere, box | 1,000 | 1.09 | 2.69 | 1.58 | 0.88 | 0.78 | 0.64 | 0.64 | 1.19 |
| sphere, box | 10,000 | 0.89 | 2.03 | 1.66 | 0.84 | 0.64 | 0.60 | 0.58 | 0.84 |
| sphere, box | 100,000 | 1.06 | 1.54 | 1.29 | 0.81 | 0.67 | 0.62 | 0.58 | 0.75 |
| sphere, box, capsule | 1,000 | 1.13 | 1.61 | 1.15 | 0.84 | 0.68 | 0.52 | 0.50 | 0.86 |
| sphere, box, capsule | 10,000 | 1.10 | 1.97 | 1.77 | 0.73 | 0.52 | 0.49 | 0.46 | 0.67 |
| sphere, box, capsule | 100,000 | 1.11 | 1.75 | 1.85 | 0.65 | 0.47 | 0.39 | 0.44 | 0.54 |
| sphere, box, capsule, triangle | 1,000 | 1.10 | 1.37 | 0.88 | 0.68 | 0.58 | 0.43 | 0.45 | 1.00 |
| sphere, box, capsule, triangle | 10,000 | 1.20 | 1.80 | 1.50 | 0.73 | 0.39 | 0.43 | 0.38 | 0.65 |
| sphere, box, capsule, triangle | 100,000 | 0.91 | 2.08 | 1.55 | 0.55 | 0.41 | 0.40 | 0.34 | 0.46 |

Mono:

| Scene | N | Flat build | Flat set + refit | Dynamic move | Sphere query | Point query | Closest ray | Nearest | Pairs |
|:--|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| sphere, box | 1,000 | 1.11 | 1.33 | 1.12 | 0.83 | 0.61 | 0.61 | 0.64 | 1.08 |
| sphere, box | 10,000 | 1.06 | 1.27 | 1.13 | 0.81 | 0.59 | 0.59 | 0.61 | 0.90 |
| sphere, box | 100,000 | 1.07 | 1.30 | 1.10 | 0.77 | 0.58 | 0.58 | 0.59 | 0.81 |
| sphere, box, capsule | 1,000 | 1.12 | 1.41 | 1.10 | 0.74 | 0.54 | 0.47 | 0.47 | 0.82 |
| sphere, box, capsule | 10,000 | 1.04 | 1.32 | 1.12 | 0.69 | 0.44 | 0.45 | 0.44 | 0.79 |
| sphere, box, capsule | 100,000 | 1.10 | 1.30 | 1.32 | 0.62 | 0.46 | 0.46 | 0.40 | 0.69 |
| sphere, box, capsule, triangle | 1,000 | 1.11 | 1.34 | 1.11 | 0.68 | 0.42 | 0.38 | 0.39 | 0.89 |
| sphere, box, capsule, triangle | 10,000 | 1.06 | 1.23 | 1.14 | 0.61 | 0.37 | 0.36 | 0.35 | 0.73 |
| sphere, box, capsule, triangle | 100,000 | 1.13 | 1.24 | 1.24 | 0.53 | 0.35 | 0.42 | 0.30 | 0.60 |

### The fitted shape, or `Shape`

Each cell is the time of one tree of the fitted shape divided by the time of one tree of `Shape`. Below 1, the fitted shape is faster.

- **Flat set + refit** is up to 1.5 times faster with the fitted shape on CoreCLR, and up to 1.25 times on Mono. The exception is two types with 1,000 primitives on CoreCLR.
- **Dynamic move** is up to 2.2 times faster on CoreCLR and up to 1.4 times on Mono, mostly with 100,000 primitives.
- **Builds, queries and pairs** mostly differ by less than 10%.

Moves of 100,000 primitives on CoreCLR vary from run to run. With four types, one tree of `Shape` took 1.8 times as long as a tree per type in one run and 3.0 times in another, and the fitted shape 1.8 and 1.6 times.

CoreCLR:

| Scene | N | Flat build | Flat set + refit | Dynamic move | Sphere query | Point query | Closest ray | Nearest | Pairs |
|:--|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| sphere, box | 1,000 | 0.99 | 1.19 | 0.91 | 0.97 | 0.98 | 1.01 | 0.92 | 0.99 |
| sphere, box | 10,000 | 0.83 | 0.89 | 0.74 | 0.96 | 0.95 | 0.97 | 0.98 | 0.98 |
| sphere, box | 100,000 | 0.97 | 0.66 | 0.46 | 0.95 | 0.94 | 0.94 | 0.85 | 0.97 |
| sphere, box, capsule | 1,000 | 1.01 | 0.71 | 0.87 | 0.97 | 0.92 | 0.97 | 0.97 | 0.98 |
| sphere, box, capsule | 10,000 | 0.99 | 0.72 | 0.97 | 0.99 | 1.01 | 1.01 | 0.99 | 0.99 |
| sphere, box, capsule | 100,000 | 0.96 | 0.80 | 0.76 | 0.92 | 0.91 | 0.96 | 0.86 | 0.97 |
| sphere, box, capsule, triangle | 1,000 | 1.02 | 0.70 | 0.88 | 1.06 | 0.97 | 0.95 | 0.98 | 0.97 |
| sphere, box, capsule, triangle | 10,000 | 1.06 | 0.78 | 1.02 | 0.98 | 0.88 | 0.97 | 0.94 | 0.96 |
| sphere, box, capsule, triangle | 100,000 | 0.98 | 0.94 | 0.51 | 0.98 | 1.01 | 0.92 | 0.92 | 0.98 |

Mono:

| Scene | N | Flat build | Flat set + refit | Dynamic move | Sphere query | Point query | Closest ray | Nearest | Pairs |
|:--|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| sphere, box | 1,000 | 1.00 | 0.84 | 0.99 | 1.00 | 0.95 | 1.00 | 1.01 | 0.98 |
| sphere, box | 10,000 | 0.99 | 0.89 | 0.99 | 0.99 | 0.99 | 0.99 | 0.99 | 0.97 |
| sphere, box | 100,000 | 0.99 | 0.80 | 0.73 | 0.97 | 0.91 | 0.97 | 0.98 | 0.97 |
| sphere, box, capsule | 1,000 | 1.01 | 0.98 | 0.97 | 0.99 | 1.04 | 1.00 | 0.99 | 1.00 |
| sphere, box, capsule | 10,000 | 0.99 | 0.96 | 0.98 | 1.00 | 0.96 | 0.99 | 1.00 | 1.00 |
| sphere, box, capsule | 100,000 | 0.99 | 0.88 | 0.88 | 0.95 | 1.01 | 1.01 | 0.96 | 1.01 |
| sphere, box, capsule, triangle | 1,000 | 0.99 | 0.96 | 0.99 | 1.00 | 0.97 | 0.98 | 1.00 | 1.01 |
| sphere, box, capsule, triangle | 10,000 | 0.95 | 0.93 | 0.98 | 1.02 | 1.01 | 0.97 | 0.96 | 0.98 |
| sphere, box, capsule, triangle | 100,000 | 0.99 | 0.90 | 0.94 | 0.93 | 0.97 | 0.97 | 0.99 | 0.98 |

## Spheres as `Shape`

This test has no mixing. It stores the same spheres as `Shape` and as `Sphere4`. It shows the cost of the type check and the larger struct.

Each cell is the `Shape` time divided by the `Sphere4` time:

| Runtime | N | Flat build | Flat set + refit | Dynamic move | Sphere query | Point query | Closest ray | Nearest | Pairs |
|:--|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| CoreCLR | 1,000 | 1.00 | 2.58 | 0.99 | 1.21 | 1.22 | 1.02 | 1.04 | 1.40 |
| CoreCLR | 10,000 | 1.03 | 1.90 | 2.28 | 1.15 | 1.17 | 1.02 | 1.01 | 1.30 |
| CoreCLR | 100,000 | 1.04 | 1.44 | 2.14 | 0.87 | 1.15 | 0.99 | 1.01 | 1.27 |
| Mono | 1,000 | 1.02 | 1.57 | 1.10 | 1.03 | 1.10 | 1.03 | 1.07 | 1.44 |
| Mono | 10,000 | 1.03 | 1.31 | 1.23 | 1.04 | 0.99 | 1.01 | 1.01 | 1.28 |
| Mono | 100,000 | 1.02 | 1.42 | 1.35 | 1.02 | 1.00 | 1.04 | 1.04 | 1.37 |

- Builds cost the same.
- Queries take up to 1.1 times as long on Mono and up to 1.2 times on CoreCLR.
- Pairs take 1.3 to 1.4 times as long, refits 1.3 to 2.6 times and moves up to 2.3 times.

If a scene has only one type, use a tree of that type.

```bash
dotnet run -c Release -f net10.0 --project tests/SpanStructures.Benchmarks -- --filter '*Sphere4,*' '*<Shape,*' --runtimes net10.0 mono80
```
