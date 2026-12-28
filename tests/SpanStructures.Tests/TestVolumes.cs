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

    /// <summary>
    /// A caller-defined volume of six planes with the usual culling tests, written apart from the library's
    /// <see cref="FrustumVolume"/>: an item is reported unless it lies outside one of the planes. Follows the rules
    /// of <see cref="IVolumeQuery{T}"/>.
    /// </summary>
    internal struct PlaneCullingVolume : IVolumeQuery<Sphere4>, IVolumeQuery<Aabb>, IVolumeQuery<Capsule>, IVolumeQuery<Triangle>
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

        private static bool Within(in HalfSpace p, in Sphere4 s) => p.Distance(s.X, s.Y, s.Z) > -s.R;

        private static bool Within(in HalfSpace p, in Capsule c)
        {
            double a = p.Distance(c.AX, c.AY, c.AZ), b = p.Distance(c.BX, c.BY, c.BZ);
            return (a > b ? a : b) > -c.R;
        }

        private static bool Within(in HalfSpace p, in Triangle t) =>
            p.Distance(t.AX, t.AY, t.AZ) > 0 || p.Distance(t.BX, t.BY, t.BZ) > 0 || p.Distance(t.CX, t.CY, t.CZ) > 0;
    }
}
