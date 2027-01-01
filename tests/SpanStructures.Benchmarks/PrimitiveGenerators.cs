using System;

namespace SpanStructures.Benchmarks
{
    /// <summary>Makes benchmark primitives of one type.</summary>
    public interface IPrimitiveGenerator<T> where T : unmanaged
    {
        /// <summary>Builds a primitive around (x, y, z) with a size from 100 to 10,000 (a sphere's radius).</summary>
        T Make(Random rng, double x, double y, double z, double size);

        /// <summary>Moves a primitive by (dx, dy, 0).</summary>
        T Shift(in T p, double dx, double dy);
    }

    public struct SphereGenerator : IPrimitiveGenerator<Sphere4>
    {
        public Sphere4 Make(Random rng, double x, double y, double z, double size) => new Sphere4(x, y, z, size);

        public Sphere4 Shift(in Sphere4 p, double dx, double dy) => new Sphere4(p.X + dx, p.Y + dy, p.Z, p.R);
    }

    /// <summary>The spheres of <see cref="SphereGenerator"/> stored as shapes: what the tag and the 80-byte stride cost.</summary>
    public struct SphereAsShapeGenerator : IPrimitiveGenerator<Shape>
    {
        public Shape Make(Random rng, double x, double y, double z, double size) => new Sphere4(x, y, z, size);

        public Shape Shift(in Shape p, double dx, double dy) => new Sphere4(p.Sphere.X + dx, p.Sphere.Y + dy, p.Sphere.Z, p.Sphere.R);
    }

    public struct AabbGenerator : IPrimitiveGenerator<Aabb>
    {
        public Aabb Make(Random rng, double x, double y, double z, double size)
        {
            double hx = size * (0.5 + rng.NextDouble()), hy = size * (0.5 + rng.NextDouble()), hz = size * (0.5 + rng.NextDouble());
            return new Aabb(x - hx, y - hy, z - hz, x + hx, y + hy, z + hz);
        }

        public Aabb Shift(in Aabb p, double dx, double dy) => new Aabb(p.MinX + dx, p.MinY + dy, p.MinZ, p.MaxX + dx, p.MaxY + dy, p.MaxZ);
    }

    public struct ObbGenerator : IPrimitiveGenerator<Obb>
    {
        public Obb Make(Random rng, double x, double y, double z, double size)
        {
            double R() => rng.NextDouble() - 0.5;
            double hx = size * (1 + R()), hy = size * (1 + R()), hz = size * (1 + R());
            return Obb.FromRotation(x, y, z, R(), R(), R(), R(), hx, hy, hz);
        }

        public Obb Shift(in Obb p, double dx, double dy)
        {
            Obb q = p;
            q.X += dx; q.Y += dy;
            return q;
        }
    }

    public struct CapsuleGenerator : IPrimitiveGenerator<Capsule>
    {
        public Capsule Make(Random rng, double x, double y, double z, double size)
        {
            double ux = rng.NextDouble() - 0.5, uy = rng.NextDouble() - 0.5, uz = rng.NextDouble() - 0.5;
            double h = size / Math.Sqrt(ux * ux + uy * uy + uz * uz);
            return new Capsule(x - ux * h, y - uy * h, z - uz * h, x + ux * h, y + uy * h, z + uz * h, 0.25 * size);
        }

        public Capsule Shift(in Capsule p, double dx, double dy) => new Capsule(p.AX + dx, p.AY + dy, p.AZ, p.BX + dx, p.BY + dy, p.BZ, p.R);
    }

    public struct TriangleGenerator : IPrimitiveGenerator<Triangle>
    {
        public Triangle Make(Random rng, double x, double y, double z, double size)
        {
            double R() => (rng.NextDouble() - 0.5) * 2 * size;
            return new Triangle(x + R(), y + R(), z + R(), x + R(), y + R(), z + R(), x + R(), y + R(), z + R());
        }

        public Triangle Shift(in Triangle p, double dx, double dy) =>
            new Triangle(p.AX + dx, p.AY + dy, p.AZ, p.BX + dx, p.BY + dy, p.BZ, p.CX + dx, p.CY + dy, p.CZ);
    }
}
