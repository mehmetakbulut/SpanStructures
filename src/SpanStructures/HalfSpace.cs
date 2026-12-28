using System.Runtime.CompilerServices;

namespace SpanStructures
{
    /// <summary>
    /// The side of a plane where N . p + D &gt; 0, the inside. With N of length 1, N . p + D is the distance of p from
    /// the plane. A Unity <c>Plane</c> has the same form: N is its <c>normal</c> and D its <c>distance</c>.
    /// </summary>
    public struct HalfSpace
    {
        /// <summary>Normal (NX, NY, NZ), which points to the inside, and offset D.</summary>
        public double NX, NY, NZ, D;

        /// <summary>Half space from its normal and offset, stored as given. Radii are only compared correctly if N has length 1.</summary>
        public HalfSpace(double nx, double ny, double nz, double d)
        {
            NX = nx; NY = ny; NZ = nz; D = d;
        }

        /// <summary>The half space on the side of the normal, bounded by the plane through the point. The normal needs no particular length.</summary>
        public static HalfSpace Through(double px, double py, double pz, double nx, double ny, double nz)
        {
            double l = System.Math.Sqrt(nx * nx + ny * ny + nz * nz);
            nx /= l; ny /= l; nz /= l;
            return new HalfSpace(nx, ny, nz, -(nx * px + ny * py + nz * pz));
        }

        /// <summary>N . p + D: positive inside, and the distance from the plane if N has length 1.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly double Distance(double x, double y, double z) => NX * x + NY * y + NZ * z + D;

        /// <summary>
        /// <see cref="Distance"/> of the corner of the box that lies deepest inside. It never decreases when the box
        /// grows, also as computed, so <c>!(Deepest(box) &lt; 0)</c> is a node test that follows the rules of
        /// <see cref="IVolumeQuery{T}"/>. NaN for an unbounded box where 0 * infinity occurs.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly double Deepest(in Box3 box) =>
            NX * (NX >= 0 ? box.MaxX : box.MinX) + NY * (NY >= 0 ? box.MaxY : box.MinY) + NZ * (NZ >= 0 ? box.MaxZ : box.MinZ) + D;
    }
}
