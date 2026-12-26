using SpanStructures;

namespace SpanStructures.Tests
{
    /// <summary>QuerySphere as a volume: the same node test and the same exact test.</summary>
    internal struct SphereVolume<T, TOps> : IVolumeQuery<T> where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        public double X, Y, Z, R;
        private TOps _ops;

        public SphereVolume(double x, double y, double z, double r) { X = x; Y = y; Z = z; R = r; _ops = default; }

        public bool MayOverlap(in Box3 nodeBox) => nodeBox.OverlapsSphere(X, Y, Z, R * FlatBvh.Slack);
        public bool Overlaps(in T item) => _ops.OverlapsSphere(item, X, Y, Z, R);
    }

    /// <summary>A box as a volume. The exact tests are the library's, which are open: touching is no overlap.</summary>
    internal struct BoxVolume : IVolumeQuery<Sphere4>, IVolumeQuery<Aabb>, IVolumeQuery<Capsule>, IVolumeQuery<Triangle>
    {
        public Aabb Box;

        public bool MayOverlap(in Box3 nodeBox) => new AabbOps().MayOverlap(Box, nodeBox);
        public bool Overlaps(in Sphere4 s) => Box.OverlapsSphere(s.X, s.Y, s.Z, s.R);
        public bool Overlaps(in Aabb b) => b.Overlaps(Box);
        public bool Overlaps(in Capsule c) => c.Overlaps(Box);
        public bool Overlaps(in Triangle t) => t.Overlaps(Box);
    }

    /// <summary>The side of a plane where N . p + D > 0. N has length 1.</summary>
    internal struct HalfSpace
    {
        public double NX, NY, NZ, D;

        /// <summary>Signed distance of the point from the plane, positive inside.</summary>
        public readonly double At(double x, double y, double z) => NX * x + NY * y + NZ * z + D;

        /// <summary><see cref="At"/> of the corner of the box that lies deepest inside.</summary>
        public readonly double Deepest(in Box3 b) => At(NX >= 0 ? b.MaxX : b.MinX, NY >= 0 ? b.MaxY : b.MinY, NZ >= 0 ? b.MaxZ : b.MinZ);
    }

    /// <summary>
    /// The space inside six planes, with the usual culling tests: an item is reported unless it lies outside one
    /// of the planes. Follows the rules of <see cref="IVolumeQuery{T}"/>.
    /// </summary>
    internal struct FrustumVolume : IVolumeQuery<Sphere4>, IVolumeQuery<Aabb>, IVolumeQuery<Capsule>, IVolumeQuery<Triangle>
    {
        public HalfSpace P0, P1, P2, P3, P4, P5;

        // Rejects only a box that is outside a plane. A NaN, from 0 * infinity for an unbounded box, keeps the node.
        public bool MayOverlap(in Box3 b) =>
            !(P0.Deepest(b) < 0 || P1.Deepest(b) < 0 || P2.Deepest(b) < 0 || P3.Deepest(b) < 0 || P4.Deepest(b) < 0 || P5.Deepest(b) < 0);

        // Each exact test accepts only what it proves, so a NaN fails. Where it can round differently from the node
        // test, it also requires the node test of the item's bounds.
        public bool Overlaps(in Sphere4 s) =>
            Within(P0, s) && Within(P1, s) && Within(P2, s) && Within(P3, s) && Within(P4, s) && Within(P5, s) &&
            MayOverlap(new SphereOps().Bounds(s));

        public bool Overlaps(in Aabb a)
        {
            if (!a.IsValid) return false;
            Box3 b = a.ToBox3();
            return P0.Deepest(b) > 0 && P1.Deepest(b) > 0 && P2.Deepest(b) > 0 && P3.Deepest(b) > 0 && P4.Deepest(b) > 0 && P5.Deepest(b) > 0;
        }

        public bool Overlaps(in Capsule c)
        {
            // an end with a NaN or an infinity matches nothing; the comparisons below would pick the other end instead
            double sum = c.AX + c.AY + c.AZ + c.BX + c.BY + c.BZ;
            if (!(sum - sum == 0)) return false;
            return Within(P0, c) && Within(P1, c) && Within(P2, c) && Within(P3, c) && Within(P4, c) && Within(P5, c) &&
                   MayOverlap(new CapsuleOps().Bounds(c));
        }

        public bool Overlaps(in Triangle t) =>
            t.IsValid && Within(P0, t) && Within(P1, t) && Within(P2, t) && Within(P3, t) && Within(P4, t) && Within(P5, t);

        private static bool Within(in HalfSpace p, in Sphere4 s) => p.At(s.X, s.Y, s.Z) > -s.R;

        private static bool Within(in HalfSpace p, in Capsule c)
        {
            double a = p.At(c.AX, c.AY, c.AZ), b = p.At(c.BX, c.BY, c.BZ);
            return (a > b ? a : b) > -c.R;
        }

        private static bool Within(in HalfSpace p, in Triangle t) =>
            p.At(t.AX, t.AY, t.AZ) > 0 || p.At(t.BX, t.BY, t.BZ) > 0 || p.At(t.CX, t.CY, t.CZ) > 0;
    }
}
