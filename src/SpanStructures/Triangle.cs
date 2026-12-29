using System.Runtime.CompilerServices;

namespace SpanStructures
{
    /// <summary>
    /// Triangle ABC (72 bytes), two-sided and without interior. Its distance is unsigned, so it contains no point
    /// and matches a query sphere only when r &gt; 0. Nothing can penetrate it, so two triangles never overlap. A
    /// triangle does overlap a sphere, box or capsule that it enters; a tree of <see cref="Shape"/> reports those
    /// pairs. A triangle with a zero cross product (B - A) x (C - A), or a NaN field, is degenerate and matches
    /// nothing, even if rounding would let a ray through it.
    /// </summary>
    public struct Triangle
    {
        /// <summary>Vertices A, B and C.</summary>
        public double AX, AY, AZ, BX, BY, BZ, CX, CY, CZ;

        /// <summary>Triangle from its vertices, in either winding.</summary>
        public Triangle(double ax, double ay, double az, double bx, double by, double bz, double cx, double cy, double cz)
        {
            AX = ax; AY = ay; AZ = az; BX = bx; BY = by; BZ = bz; CX = cx; CY = cy; CZ = cz;
        }

        /// <summary>False if the squared length of (B - A) x (C - A) is zero (or underflows to zero) or NaN.</summary>
        public readonly bool IsValid
        {
            get
            {
                Normal(out double nx, out double ny, out double nz);
                return nx * nx + ny * ny + nz * nz > 0;
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private readonly void Normal(out double nx, out double ny, out double nz)
        {
            double abx = BX - AX, aby = BY - AY, abz = BZ - AZ, acx = CX - AX, acy = CY - AY, acz = CZ - AZ;
            nx = aby * acz - abz * acy;
            ny = abz * acx - abx * acz;
            nz = abx * acy - aby * acx;
        }

        /// <summary>
        /// Squared distance from the point to the triangle: to the plane when the point projects inside (all three
        /// edge orientations agree), else to the nearest edge. +inf for a degenerate triangle, NaN for a NaN point.
        /// </summary>
        public readonly double DistanceSq(double x, double y, double z)
        {
            if (double.IsNaN(x + y + z)) return double.NaN;
            Normal(out double nx, out double ny, out double nz);
            double nn = nx * nx + ny * ny + nz * nz;
            if (!(nn > 0)) return double.PositiveInfinity;
            if (Side(AX, AY, AZ, BX, BY, BZ, x, y, z, nx, ny, nz) >= 0 &&
                Side(BX, BY, BZ, CX, CY, CZ, x, y, z, nx, ny, nz) >= 0 &&
                Side(CX, CY, CZ, AX, AY, AZ, x, y, z, nx, ny, nz) >= 0)
            {
                double d = nx * (x - AX) + ny * (y - AY) + nz * (z - AZ);
                return d * d / nn;
            }
            double e = SegmentDistanceSq(AX, AY, AZ, BX, BY, BZ, x, y, z);
            double f = SegmentDistanceSq(BX, BY, BZ, CX, CY, CZ, x, y, z);
            if (f < e) e = f;
            f = SegmentDistanceSq(CX, CY, CZ, AX, AY, AZ, x, y, z);
            return f < e ? f : e;
        }

        /// <summary>n . ((Q - P) x (X - P)): non-negative when X is on the inner side of edge PQ.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double Side(double px, double py, double pz, double qx, double qy, double qz,
                                   double x, double y, double z, double nx, double ny, double nz)
        {
            double ex = qx - px, ey = qy - py, ez = qz - pz, wx = x - px, wy = y - py, wz = z - pz;
            return nx * (ey * wz - ez * wy) + ny * (ez * wx - ex * wz) + nz * (ex * wy - ey * wx);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double SegmentDistanceSq(double ax, double ay, double az, double bx, double by, double bz, double x, double y, double z)
        {
            double abx = bx - ax, aby = by - ay, abz = bz - az;
            double dd = abx * abx + aby * aby + abz * abz;
            double t = 0;
            if (dd > 0)
            {
                t = ((x - ax) * abx + (y - ay) * aby + (z - az) * abz) / dd;
                t = t < 0 ? 0 : (t > 1 ? 1 : t);
            }
            double dx = ax + t * abx - x, dy = ay + t * aby - y, dz = az + t * abz - z;
            return dx * dx + dy * dy + dz * dz;
        }

        /// <summary>Unsigned distance from the point to the triangle.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly double Distance(double x, double y, double z) => System.Math.Sqrt(DistanceSq(x, y, z));

        /// <summary>Distance &lt; r; never true when r &lt;= 0.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly bool OverlapsSphere(double x, double y, double z, double r) => r > 0 && DistanceSq(x, y, z) < r * r;

        /// <summary>
        /// Two-sided watertight ray test (Woop, Benthin and Wald, JCGT 2013): rays through an edge or vertex shared by
        /// adjacent triangles hit at least one of them. Hits on edges count (closed). Returns t &gt;= 0, or +inf on a
        /// miss, for a degenerate triangle, and for a ray lying in the triangle's plane.
        /// </summary>
        public readonly double Ray(in RayQuery q)
        {
            double adx = q.DX < 0 ? -q.DX : q.DX, ady = q.DY < 0 ? -q.DY : q.DY, adz = q.DZ < 0 ? -q.DZ : q.DZ;
            int kz = adx > ady ? (adx > adz ? 0 : 2) : (ady > adz ? 1 : 2);
            int kx = kz == 2 ? 0 : kz + 1, ky = kx == 2 ? 0 : kx + 1;
            double dz = Pick(q.DX, q.DY, q.DZ, kz);
            if (dz < 0) { int k = kx; kx = ky; ky = k; }
            double sx = Pick(q.DX, q.DY, q.DZ, kx) / dz, sy = Pick(q.DX, q.DY, q.DZ, ky) / dz;

            double ax = AX - q.OX, ay = AY - q.OY, az = AZ - q.OZ;
            double bx = BX - q.OX, by = BY - q.OY, bz = BZ - q.OZ;
            double cx = CX - q.OX, cy = CY - q.OY, cz = CZ - q.OZ;
            double akz = Pick(ax, ay, az, kz), bkz = Pick(bx, by, bz, kz), ckz = Pick(cx, cy, cz, kz);
            double tax = Pick(ax, ay, az, kx) - sx * akz, tay = Pick(ax, ay, az, ky) - sy * akz;
            double tbx = Pick(bx, by, bz, kx) - sx * bkz, tby = Pick(bx, by, bz, ky) - sy * bkz;
            double tcx = Pick(cx, cy, cz, kx) - sx * ckz, tcy = Pick(cx, cy, cz, ky) - sy * ckz;

            double u = tcx * tby - tcy * tbx;
            double v = tax * tcy - tay * tcx;
            double w = tbx * tay - tby * tax;
            if ((u < 0 || v < 0 || w < 0) && (u > 0 || v > 0 || w > 0)) return double.PositiveInfinity;
            double det = u + v + w;
            if (det == 0) return double.PositiveInfinity;
            double sz = 1 / dz;
            double tt = u * (sz * akz) + v * (sz * bkz) + w * (sz * ckz);
            if (det > 0 ? tt < 0 : tt > 0) return double.PositiveInfinity;
            double t = tt / det;
            // validity last: a miss returns +inf either way, and most tests miss
            return t >= 0 && IsValid ? t : double.PositiveInfinity;
        }

        /// <summary>
        /// Distance a sphere of radius <paramref name="r"/> travels along the normalized ray before it touches this
        /// triangle, 0 if it touches at the start, +inf if it never does or the triangle is degenerate. With r = 0 this
        /// is <see cref="Ray"/>. +inf for a negative or NaN r.
        /// <para>
        /// The sphere first touches the face where its center reaches the plane moved by r toward the origin, if that
        /// point projects inside the triangle. Otherwise it first touches an edge or a vertex: the earliest of the three
        /// vertex spheres and the three edge cylinders of radius r. Adjacent triangles share those, so a sphere cannot
        /// slip between them.
        /// </para>
        /// </summary>
        public readonly double SweepSphere(in RayQuery q, double r)
        {
            if (!(r > 0)) return r == 0 ? Ray(q) : double.PositiveInfinity;
            Normal(out double nx, out double ny, out double nz);
            double nn = nx * nx + ny * ny + nz * nz;
            if (!(nn > 0)) return double.PositiveInfinity;
            double start = DistanceSq(q.OX, q.OY, q.OZ);
            if (start <= r * r) return 0;
            if (double.IsNaN(start)) return double.PositiveInfinity;
            // m and nd are the height of the origin above the plane and the rate it changes, both times |n|
            double m = nx * (q.OX - AX) + ny * (q.OY - AY) + nz * (q.OZ - AZ);
            double nd = nx * q.DX + ny * q.DY + nz * q.DZ;
            double gap = (m < 0 ? -m : m) - r * System.Math.Sqrt(nn);
            if (gap > 0)
            {
                // The origin is outside the slab of thickness 2r around the plane. A sphere that moves away from the
                // plane still goes on to the edges: the normal of a sliver is mostly rounding, and its edges are not.
                double approach = m > 0 ? -nd : nd;
                if (approach > 0)
                {
                    double t = gap / approach;
                    double x = q.OX + t * q.DX, y = q.OY + t * q.DY, z = q.OZ + t * q.DZ;
                    if (Side(AX, AY, AZ, BX, BY, BZ, x, y, z, nx, ny, nz) >= 0 &&
                        Side(BX, BY, BZ, CX, CY, CZ, x, y, z, nx, ny, nz) >= 0 &&
                        Side(CX, CY, CZ, AX, AY, AZ, x, y, z, nx, ny, nz) >= 0) return t;
                }
            }
            double best = new Sphere4(AX, AY, AZ, r).Ray(q.OX, q.OY, q.OZ, q.DX, q.DY, q.DZ);
            double e = new Sphere4(BX, BY, BZ, r).Ray(q.OX, q.OY, q.OZ, q.DX, q.DY, q.DZ);
            if (e < best) best = e;
            e = new Sphere4(CX, CY, CZ, r).Ray(q.OX, q.OY, q.OZ, q.DX, q.DY, q.DZ);
            if (e < best) best = e;
            best = new Capsule(AX, AY, AZ, BX, BY, BZ, r).BodyRay(q, best);
            best = new Capsule(BX, BY, BZ, CX, CY, CZ, r).BodyRay(q, best);
            return new Capsule(CX, CY, CZ, AX, AY, AZ, r).BodyRay(q, best);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double Pick(double x, double y, double z, int axis) => axis == 0 ? x : axis == 1 ? y : z;

        /// <summary>The bounds meet the box; touching counts. False for an invalid triangle.</summary>
        internal readonly bool BoundsMeet(in Box3 box) =>
            !((AX > box.MaxX && BX > box.MaxX && CX > box.MaxX) || (AX < box.MinX && BX < box.MinX && CX < box.MinX) ||
              (AY > box.MaxY && BY > box.MaxY && CY > box.MaxY) || (AY < box.MinY && BY < box.MinY && CY < box.MinY) ||
              (AZ > box.MaxZ && BZ > box.MaxZ && CZ > box.MaxZ) || (AZ < box.MinZ && BZ < box.MinZ && CZ < box.MinZ)) && IsValid;

        /// <summary>
        /// Overlap with a capsule: the squared distance from the triangle to the segment AB is below R * R, and the
        /// bounds of the two meet. A segment that touches or crosses the triangle is at distance 0. Never true when
        /// R &lt;= 0. With A == B the distance test is <c>OverlapsSphere(A, R)</c>. The bounds only matter when the
        /// two touch to within rounding; they keep the pairs of a <see cref="Shape"/> tree independent of its nodes.
        /// </summary>
        public readonly bool Overlaps(in Capsule capsule)
        {
            double rr = capsule.R * capsule.R;
            if (!(capsule.R > 0 && rr > 0)) return false;
            double dx = capsule.BX - capsule.AX, dy = capsule.BY - capsule.AY, dz = capsule.BZ - capsule.AZ;
            // an end with a NaN or an infinity matches nothing
            double q = dx + dy + dz;
            if (!(q - q == 0)) return false;
            // also false for an invalid triangle
            if (!BoundsMeet(new CapsuleOps().Bounds(capsule))) return false;
            // the nearest point of the segment is an end, ...
            if (DistanceSq(capsule.AX, capsule.AY, capsule.AZ) < rr || DistanceSq(capsule.BX, capsule.BY, capsule.BZ) < rr) return true;
            if (dx == 0 && dy == 0 && dz == 0) return false;
            // ... or the point where the segment goes through the triangle, ...
            var ray = new RayQuery { OX = capsule.AX, OY = capsule.AY, OZ = capsule.AZ, DX = dx, DY = dy, DZ = dz };
            if (Ray(ray) <= 1) return true;
            // ... or a point nearest to an edge
            return Capsule.SegmentSegmentDistanceSq(capsule, new Capsule(AX, AY, AZ, BX, BY, BZ, 0)) < rr ||
                   Capsule.SegmentSegmentDistanceSq(capsule, new Capsule(BX, BY, BZ, CX, CY, CZ, 0)) < rr ||
                   Capsule.SegmentSegmentDistanceSq(capsule, new Capsule(CX, CY, CZ, AX, AY, AZ, 0)) < rr;
        }

        /// <summary>
        /// Overlap with a box: some point of the triangle is strictly inside the box. A triangle that only touches
        /// the surface does not overlap, and no triangle overlaps a flat box, which has no inside. Separating-axis
        /// test over the box axes, the triangle normal and the nine cross products of a box axis with an edge
        /// (Akenine-Moller, Fast 3D Triangle-Box Overlap Testing), with touching counted as separate.
        /// </summary>
        public readonly bool Overlaps(in Aabb box)
        {
            // false for an invalid, NaN or flat box
            if (!(box.MinX < box.MaxX && box.MinY < box.MaxY && box.MinZ < box.MaxZ)) return false;
            if ((AX >= box.MaxX && BX >= box.MaxX && CX >= box.MaxX) || (AX <= box.MinX && BX <= box.MinX && CX <= box.MinX) ||
                (AY >= box.MaxY && BY >= box.MaxY && CY >= box.MaxY) || (AY <= box.MinY && BY <= box.MinY && CY <= box.MinY) ||
                (AZ >= box.MaxZ && BZ >= box.MaxZ && CZ >= box.MaxZ) || (AZ <= box.MinZ && BZ <= box.MinZ && CZ <= box.MinZ)) return false;
            Normal(out double nx, out double ny, out double nz);
            if (!(nx * nx + ny * ny + nz * nz > 0)) return false;
            if (Separates(box, nx, ny, nz)) return false;
            // a box axis crossed with the edge (ex, ey, ez) is (0, -ez, ey), (ez, 0, -ex) or (-ey, ex, 0)
            double ex = BX - AX, ey = BY - AY, ez = BZ - AZ;
            if (Separates(box, 0, -ez, ey) || Separates(box, ez, 0, -ex) || Separates(box, -ey, ex, 0)) return false;
            ex = CX - BX; ey = CY - BY; ez = CZ - BZ;
            if (Separates(box, 0, -ez, ey) || Separates(box, ez, 0, -ex) || Separates(box, -ey, ex, 0)) return false;
            ex = AX - CX; ey = AY - CY; ez = AZ - CZ;
            return !(Separates(box, 0, -ez, ey) || Separates(box, ez, 0, -ex) || Separates(box, -ey, ex, 0));
        }

        /// <summary>
        /// On the axis (x, y, z) the triangle lies at or beyond an end of the box. An axis on which the box has no
        /// extent separates nothing: a zero axis, from an edge parallel to a box axis, or one that underflows.
        /// </summary>
        private readonly bool Separates(in Aabb box, double x, double y, double z)
        {
            double a = x * AX + y * AY + z * AZ, b = x * BX + y * BY + z * BZ, c = x * CX + y * CY + z * CZ;
            double lo = a < b ? a : b, hi = a > b ? a : b;
            if (c < lo) lo = c;
            if (c > hi) hi = c;
            double boxLo = Toward(x, box.MinX, box.MaxX) + Toward(y, box.MinY, box.MaxY) + Toward(z, box.MinZ, box.MaxZ);
            double boxHi = Toward(x, box.MaxX, box.MinX) + Toward(y, box.MaxY, box.MinY) + Toward(z, box.MaxZ, box.MinZ);
            return boxLo < boxHi && (hi <= boxLo || lo >= boxHi);
        }

        /// <summary>n times the bound that n points away from; 0 for n == 0, so an infinite bound cannot make a NaN.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double Toward(double n, double whenPositive, double whenNegative) =>
            n > 0 ? n * whenPositive : (n < 0 ? n * whenNegative : 0);
    }

    /// <summary>
    /// Ops for <see cref="Triangle"/>. The DynamicTree margin is marginAbsolute + marginRelative * (half the largest
    /// extent of the bounds). Triangles never overlap each other, so <see cref="MayOverlap"/> and
    /// <see cref="Overlaps"/> are always false and pair traversal visits nothing.
    /// </summary>
    public struct TriangleOps : IPrimitiveOps<Triangle>
    {
        /// <summary>An invalid triangle's bounds are <see cref="Box3.Empty"/>, which <see cref="Box3.Encapsulate(in Box3)"/> leaves unchanged.</summary>
#if NET7_0_OR_GREATER
        public void Grow(in Triangle p, ref Box3 box) => box.Encapsulate(Bounds(p));
#else
        // Math.Min and Math.Max are slow on Mono, so they run only where a vertex lies outside the box. The .NET 10 JIT
        // compiles them branch-free, which beats these branches.
        public void Grow(in Triangle p, ref Box3 box)
        {
            if (!p.IsValid) return;
            GrowAxis(p.AX, p.BX, p.CX, ref box.MinX, ref box.MaxX);
            GrowAxis(p.AY, p.BY, p.CY, ref box.MinY, ref box.MaxY);
            GrowAxis(p.AZ, p.BZ, p.CZ, ref box.MinZ, ref box.MaxZ);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static void GrowAxis(double a, double b, double c, ref double min, ref double max)
        {
            // | instead of ||: vertex order is random, so short-circuit branches mispredict
            if ((a < min) | (b < min) | (c < min)) min = System.Math.Min(System.Math.Min(a, b), c);
            if ((a > max) | (b > max) | (c > max)) max = System.Math.Max(System.Math.Max(a, b), c);
        }
#endif

        /// <summary>
        /// <see cref="Box3.Empty"/> for an invalid triangle, so it cannot hide other proxies in a DynamicTree. A valid one
        /// has no NaN vertex (a NaN makes the normal NaN), so Math.Min and Math.Max are safe here; they compile
        /// branch-free, and vertex order mispredicts the comparison form.
        /// </summary>
        public Box3 Bounds(in Triangle p)
        {
            if (!p.IsValid) return Box3.Empty;
            Box3 b;
            b.MinX = System.Math.Min(System.Math.Min(p.AX, p.BX), p.CX); b.MaxX = System.Math.Max(System.Math.Max(p.AX, p.BX), p.CX);
            b.MinY = System.Math.Min(System.Math.Min(p.AY, p.BY), p.CY); b.MaxY = System.Math.Max(System.Math.Max(p.AY, p.BY), p.CY);
            b.MinZ = System.Math.Min(System.Math.Min(p.AZ, p.BZ), p.CZ); b.MaxZ = System.Math.Max(System.Math.Max(p.AZ, p.BZ), p.CZ);
            return b;
        }

        /// <summary>The vertex mean, clamped to the bounds so rounding cannot move it outside.</summary>
        public void Centroid(in Triangle p, out double x, out double y, out double z)
        {
            x = Mean(p.AX, p.BX, p.CX);
            y = Mean(p.AY, p.BY, p.CY);
            z = Mean(p.AZ, p.BZ, p.CZ);
        }

        /// <inheritdoc/>
        public double Center(in Triangle p, int axis) =>
            axis == 0 ? Mean(p.AX, p.BX, p.CX) : axis == 1 ? Mean(p.AY, p.BY, p.CY) : Mean(p.AZ, p.BZ, p.CZ);

        /// <summary>
        /// Mean clamped to [min, max] of its inputs. Rounding rarely moves it outside, so the bounds are computed only then;
        /// &amp; instead of &amp;&amp; keeps the test free of mispredicted branches.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double Mean(double a, double b, double c)
        {
            const double third = 1.0 / 3;
            double m = a * third + b * third + c * third;
            if ((m < a) & (m < b) & (m < c)) return System.Math.Min(System.Math.Min(a, b), c);
            if ((m > a) & (m > b) & (m > c)) return System.Math.Max(System.Math.Max(a, b), c);
            return m;
        }

        /// <inheritdoc/>
        public Box3 FatBounds(in Triangle p, double marginAbsolute, double marginRelative)
        {
            var b = Bounds(p);
            double m = marginAbsolute;
            if (marginRelative != 0)
            {
                double ex = b.MaxX - b.MinX, ey = b.MaxY - b.MinY, ez = b.MaxZ - b.MinZ;
                m += marginRelative * 0.5 * (ex > ey ? (ex > ez ? ex : ez) : (ey > ez ? ey : ez));
            }
            b.MinX -= m; b.MinY -= m; b.MinZ -= m;
            b.MaxX += m; b.MaxY += m; b.MaxZ += m;
            return b;
        }

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool OverlapsSphere(in Triangle p, double x, double y, double z, double r) => p.OverlapsSphere(x, y, z, r);

        /// <summary>Always false: a triangle has no interior.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool ContainsPoint(in Triangle p, double x, double y, double z) => false;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public double Ray(in Triangle p, in RayQuery ray) => p.Ray(ray);

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public double Distance(in Triangle p, double x, double y, double z) => p.Distance(x, y, z);

        /// <summary>Always false: triangles never overlap each other.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool MayOverlap(in Triangle p, in Box3 box) => false;

        /// <summary>Always false: triangles never overlap each other.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool Overlaps(in Triangle a, in Triangle b) => false;
    }
}
