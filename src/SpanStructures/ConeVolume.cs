using System.Runtime.CompilerServices;

namespace SpanStructures
{
    /// <summary>
    /// A ready-made <see cref="IVolumeQuery{T}"/>: a solid cone with a flat base, such as the reach of a spot light
    /// or a field of view. It works on trees of <see cref="Sphere4"/>, <see cref="Aabb"/>, <see cref="Obb"/>,
    /// <see cref="Capsule"/>, <see cref="Triangle"/> and <see cref="Shape"/>.
    /// <para>
    /// The tests are exact up to rounding: a primitive overlaps when it enters the cone, and touching is not enough.
    /// </para>
    /// <list type="bullet">
    /// <item>A sphere overlaps when the signed distance from its center to the cone is below R, so a negative R
    /// shrinks the match by |R|.</item>
    /// <item>A capsule overlaps when the least such distance along its segment is below R. A search along the segment
    /// finds it, so a capsule within about 1e-13 of its length of touching can go either way.</item>
    /// <item>A triangle or a box, flat or not, overlaps when one of its points is inside the cone, deeper than
    /// rounding can move it: about 1e-13 of the size of the cone and of its distance from the origin, and for an
    /// <see cref="Obb"/> also of the size and distance of the box.</item>
    /// </list>
    /// <para>
    /// An invalid primitive is not reported. An <see cref="Aabb"/> can have infinite bounds. A cone whose height is not positive,
    /// whose half angle is not between 0 and 90 degrees, or whose direction cannot be normalized reports nothing, and so
    /// does <c>default</c>.
    /// </para>
    /// </summary>
    public struct ConeVolume : IVolumeQuery<Sphere4>, IVolumeQuery<Aabb>, IVolumeQuery<Obb>, IVolumeQuery<Capsule>, IVolumeQuery<Triangle>,
        IVolumeQuery<Shape>, IVolumeQuery<Shape56>, IVolumeQuery<Shape72>, IVolumeQuery<Shape80>
    {
        private const double InvPhi = 0.6180339887498949;
        /// <summary>The search along a segment stops when its interval is 0.618^64 of the segment.</summary>
        private const int MaxSteps = 64;

        /// <summary>Apex, axis of length 1, and a direction of length 1 perpendicular to the axis.</summary>
        private double _px, _py, _pz, _dx, _dy, _dz, _ex, _ey, _ez;
        /// <summary>Height, radius of the base, length of the side, and cosine and sine of the half angle. NaN if the cone is invalid.</summary>
        private double _h, _radius, _side, _cos, _sin;
        /// <summary>
        /// How deep inside a point of a triangle or a box must be to count: more than rounding can move it, so that
        /// one which only touches the cone is not reported.
        /// </summary>
        private double _margin;
        private Aabb _bounds;
        /// <summary>The base and eight planes that touch the side, for the node test.</summary>
        private HalfSpace _base, _s0, _s1, _s2, _s3, _s4, _s5, _s6, _s7;

        /// <summary>
        /// The cone with its apex at (apexX, apexY, apexZ) that opens along the direction (dirX, dirY, dirZ), which
        /// needs no particular length. Its base is at <paramref name="height"/> from the apex, and its side makes the
        /// angle <paramref name="halfAngle"/>, in radians, with the axis.
        /// </summary>
        public ConeVolume(double apexX, double apexY, double apexZ, double dirX, double dirY, double dirZ, double height, double halfAngle)
        {
            this = default;
            double l = System.Math.Sqrt(dirX * dirX + dirY * dirY + dirZ * dirZ);
            double dx = dirX / l, dy = dirY / l, dz = dirZ / l;
            double check = apexX + apexY + apexZ + dx + dy + dz;
            if (!(check - check == 0 && height > 0 && height < double.PositiveInfinity && halfAngle > 0 && halfAngle < 0.5 * System.Math.PI))
            {
                _h = _radius = _side = _cos = _sin = _margin = double.NaN;
                _bounds = new Aabb(double.NaN, double.NaN, double.NaN, double.NaN, double.NaN, double.NaN);
                return;
            }
            _px = apexX; _py = apexY; _pz = apexZ; _dx = dx; _dy = dy; _dz = dz;
            _h = height;
            _cos = System.Math.Cos(halfAngle);
            _sin = System.Math.Sin(halfAngle);
            _radius = height * (_sin / _cos);
            _side = height / _cos;
            _margin = 1e-13 * (Abs(apexX) + Abs(apexY) + Abs(apexZ) + _side);

            // e = axis x (the world axis it is least aligned with), f = axis x e
            double ax = Abs(dx), ay = Abs(dy), az = Abs(dz);
            double ex, ey, ez;
            if (ax <= ay && ax <= az) { ex = 0; ey = dz; ez = -dy; }
            else if (ay <= az) { ex = -dz; ey = 0; ez = dx; }
            else { ex = dy; ey = -dx; ez = 0; }
            l = System.Math.Sqrt(ex * ex + ey * ey + ez * ez);
            ex /= l; ey /= l; ez /= l;
            double fx = dy * ez - dz * ey, fy = dz * ex - dx * ez, fz = dx * ey - dy * ex;
            _ex = ex; _ey = ey; _ez = ez;

            double bx = apexX + height * dx, by = apexY + height * dy, bz = apexZ + height * dz;
            double rx = _radius * System.Math.Sqrt(Positive(1 - dx * dx)), ry = _radius * System.Math.Sqrt(Positive(1 - dy * dy)), rz = _radius * System.Math.Sqrt(Positive(1 - dz * dz));
            _bounds = new Aabb(Min(apexX, bx - rx), Min(apexY, by - ry), Min(apexZ, bz - rz), Max(apexX, bx + rx), Max(apexY, by + ry), Max(apexZ, bz + rz));
            _base = new HalfSpace(-dx, -dy, -dz, dx * bx + dy * by + dz * bz);
            const double D = 0.7071067811865476;
            _s0 = Side(ex, ey, ez);
            _s1 = Side(D * (ex + fx), D * (ey + fy), D * (ez + fz));
            _s2 = Side(fx, fy, fz);
            _s3 = Side(D * (fx - ex), D * (fy - ey), D * (fz - ez));
            _s4 = Side(-ex, -ey, -ez);
            _s5 = Side(-D * (ex + fx), -D * (ey + fy), -D * (ez + fz));
            _s6 = Side(-fx, -fy, -fz);
            _s7 = Side(D * (ex - fx), D * (ey - fy), D * (ez - fz));
        }

        /// <summary>The bounds of the cone. Invalid if the cone is.</summary>
        public readonly Aabb Bounds => _bounds;

        /// <summary>The plane through the apex that touches the side along the direction m from the axis, with the cone inside.</summary>
        private readonly HalfSpace Side(double mx, double my, double mz)
        {
            double nx = _sin * _dx - _cos * mx, ny = _sin * _dy - _cos * my, nz = _sin * _dz - _cos * mz;
            return new HalfSpace(nx, ny, nz, -(nx * _px + ny * _py + nz * _pz));
        }

        /// <summary>
        /// False only for a node box that misses the bounds of the cone, or lies outside its base or one of eight
        /// planes that touch its side.
        /// </summary>
        public bool MayOverlap(in Box3 nodeBox) =>
            _h > 0 && new AabbOps().MayOverlap(_bounds, nodeBox) &&
            !(_base.Deepest(nodeBox) < 0 || _s0.Deepest(nodeBox) < 0 || _s1.Deepest(nodeBox) < 0 || _s2.Deepest(nodeBox) < 0 ||
              _s3.Deepest(nodeBox) < 0 || _s4.Deepest(nodeBox) < 0 || _s5.Deepest(nodeBox) < 0 || _s6.Deepest(nodeBox) < 0 ||
              _s7.Deepest(nodeBox) < 0);

        // The exact tests round differently from the node test, so each also requires the node test of the item's bounds.

        /// <summary>The signed distance from the center of the sphere to the cone is below R.</summary>
        public bool Overlaps(in Sphere4 item) =>
            SignedDistance(item.X, item.Y, item.Z) < item.R && MayOverlap(new SphereOps().Bounds(item));

        /// <summary>The least signed distance from the segment to the cone is below R.</summary>
        public bool Overlaps(in Capsule item) =>
            MayOverlap(new CapsuleOps().Bounds(item)) && SegmentWithin(item.AX, item.AY, item.AZ, item.BX, item.BY, item.BZ, item.R);

        /// <summary>
        /// A point of the triangle is inside the cone: on an edge, or where the cone goes through the triangle without
        /// reaching an edge.
        /// </summary>
        public bool Overlaps(in Triangle item)
        {
            if (!item.IsValid || !MayOverlap(new TriangleOps().Bounds(item))) return false;
            if (SegmentWithin(item.AX, item.AY, item.AZ, item.BX, item.BY, item.BZ, -_margin) ||
                SegmentWithin(item.BX, item.BY, item.BZ, item.CX, item.CY, item.CZ, -_margin) ||
                SegmentWithin(item.CX, item.CY, item.CZ, item.AX, item.AY, item.AZ, -_margin)) return true;
            double abx = item.BX - item.AX, aby = item.BY - item.AY, abz = item.BZ - item.AZ;
            double bcx = item.CX - item.BX, bcy = item.CY - item.BY, bcz = item.CZ - item.BZ;
            double cax = item.AX - item.CX, cay = item.AY - item.CY, caz = item.AZ - item.CZ;
            // n = AB x AC
            double nx = cay * abz - caz * aby, ny = caz * abx - cax * abz, nz = cax * aby - cay * abx;
            if (!PlaneWitness(nx, ny, nz, item.AX, item.AY, item.AZ, out double x, out double y, out double z)) return false;
            if (!(SignedDistance(x, y, z) < -_margin)) return false;
            // the witness is on the same side of the three edges
            return Turn(abx, aby, abz, x - item.AX, y - item.AY, z - item.AZ, nx, ny, nz) >= 0 &&
                   Turn(bcx, bcy, bcz, x - item.BX, y - item.BY, z - item.BZ, nx, ny, nz) >= 0 &&
                   Turn(cax, cay, caz, x - item.CX, y - item.CY, z - item.CZ, nx, ny, nz) >= 0;
        }

        /// <summary>
        /// A point of the box is inside the cone: the box holds the middle of the axis, an edge enters the cone, or the
        /// cone goes through a face without reaching an edge.
        /// </summary>
        public bool Overlaps(in Aabb item)
        {
            if (!item.IsValid) return false;
            double q = item.MinX + item.MinY + item.MinZ + item.MaxX + item.MaxY + item.MaxZ;
            if (q - q == 0) return OverlapsFinite(item);
            // only the part of the item inside the bounds of the cone can enter it, and that part is finite
            return item.Overlaps(_bounds) && OverlapsFinite(item.Clip(_bounds));
        }

        private bool OverlapsFinite(in Aabb item) => MayOverlap(item.ToBox3()) && Enters(item);

        /// <summary>As for <see cref="Aabb"/>, in the frame of the box.</summary>
        public bool Overlaps(in Obb item)
        {
            if (!item.IsValid) return false;
            item.AxisW(out double wx, out double wy, out double wz);
            if (!MayOverlap(item.WorldBounds(wx, wy, wz))) return false;
            // only the fields that Enters reads are moved; the bounds and the planes stay in the world
            ConeVolume cone = this;
            item.ToLocal(wx, wy, wz, _px, _py, _pz, out cone._px, out cone._py, out cone._pz);
            ToFrame(item, wx, wy, wz, _dx, _dy, _dz, out cone._dx, out cone._dy, out cone._dz);
            ToFrame(item, wx, wy, wz, _ex, _ey, _ez, out cone._ex, out cone._ey, out cone._ez);
            // moving the cone rounds at the scale of the box and of its distance from the origin
            cone._margin = _margin + 1e-13 * (Abs(item.X) + Abs(item.Y) + Abs(item.Z) + item.HU + item.HV + item.HW);
            return cone.Enters(item.Local);
        }

        /// <summary>The direction in the frame of the box, whose third axis is (wx, wy, wz).</summary>
        private static void ToFrame(in Obb box, double wx, double wy, double wz, double x, double y, double z, out double u, out double v, out double w)
        {
            u = x * box.UX + y * box.UY + z * box.UZ;
            v = x * box.VX + y * box.VY + z * box.VZ;
            w = x * wx + y * wy + z * wz;
        }

        private readonly bool Enters(in Aabb item)
        {
            double half = 0.5 * _h;
            if (item.ContainsPoint(_px + half * _dx, _py + half * _dy, _pz + half * _dz)) return true;
            double x0 = item.MinX, y0 = item.MinY, z0 = item.MinZ, x1 = item.MaxX, y1 = item.MaxY, z1 = item.MaxZ;
            if (SegmentWithin(x0, y0, z0, x1, y0, z0, -_margin) || SegmentWithin(x0, y1, z0, x1, y1, z0, -_margin) ||
                SegmentWithin(x0, y0, z1, x1, y0, z1, -_margin) || SegmentWithin(x0, y1, z1, x1, y1, z1, -_margin) ||
                SegmentWithin(x0, y0, z0, x0, y1, z0, -_margin) || SegmentWithin(x1, y0, z0, x1, y1, z0, -_margin) ||
                SegmentWithin(x0, y0, z1, x0, y1, z1, -_margin) || SegmentWithin(x1, y0, z1, x1, y1, z1, -_margin) ||
                SegmentWithin(x0, y0, z0, x0, y0, z1, -_margin) || SegmentWithin(x1, y0, z0, x1, y0, z1, -_margin) ||
                SegmentWithin(x0, y1, z0, x0, y1, z1, -_margin) || SegmentWithin(x1, y1, z0, x1, y1, z1, -_margin)) return true;
            double x, y, z;
            return (PlaneWitness(1, 0, 0, x0, y0, z0, out x, out y, out z) && y0 <= y && y <= y1 && z0 <= z && z <= z1 && SignedDistance(x, y, z) < -_margin) ||
                   (PlaneWitness(1, 0, 0, x1, y0, z0, out x, out y, out z) && y0 <= y && y <= y1 && z0 <= z && z <= z1 && SignedDistance(x, y, z) < -_margin) ||
                   (PlaneWitness(0, 1, 0, x0, y0, z0, out x, out y, out z) && x0 <= x && x <= x1 && z0 <= z && z <= z1 && SignedDistance(x, y, z) < -_margin) ||
                   (PlaneWitness(0, 1, 0, x0, y1, z0, out x, out y, out z) && x0 <= x && x <= x1 && z0 <= z && z <= z1 && SignedDistance(x, y, z) < -_margin) ||
                   (PlaneWitness(0, 0, 1, x0, y0, z0, out x, out y, out z) && x0 <= x && x <= x1 && y0 <= y && y <= y1 && SignedDistance(x, y, z) < -_margin) ||
                   (PlaneWitness(0, 0, 1, x0, y0, z1, out x, out y, out z) && x0 <= x && x <= x1 && y0 <= y && y <= y1 && SignedDistance(x, y, z) < -_margin);
        }

        /// <summary>The test of the primitive the shape holds; false for an empty shape.</summary>
        public bool Overlaps(in Shape item) => ShapeVolumes.Overlaps<Shape, ShapeLayout, ConeVolume>(ref this, item);

        /// <inheritdoc cref="Overlaps(in Shape)"/>
        public bool Overlaps(in Shape56 item) => ShapeVolumes.Overlaps<Shape56, Shape56Layout, ConeVolume>(ref this, item);

        /// <inheritdoc cref="Overlaps(in Shape)"/>
        public bool Overlaps(in Shape72 item) => ShapeVolumes.Overlaps<Shape72, Shape72Layout, ConeVolume>(ref this, item);

        /// <inheritdoc cref="Overlaps(in Shape)"/>
        public bool Overlaps(in Shape80 item) => ShapeVolumes.Overlaps<Shape80, Shape80Layout, ConeVolume>(ref this, item);

        /// <summary>
        /// Distance from the point to the surface of the cone, negative inside. NaN for a NaN or infinite point and
        /// for an invalid cone.
        /// </summary>
        public readonly double SignedDistance(double x, double y, double z)
        {
            // In the half plane through the axis and the point, the cone is a triangle: the apex at (0, 0), the
            // center of the base at (h, 0) and the rim at (h, radius). The point is at (a, rho).
            double vx = x - _px, vy = y - _py, vz = z - _pz;
            double a = vx * _dx + vy * _dy + vz * _dz;
            double wx = vx - a * _dx, wy = vy - a * _dy, wz = vz - a * _dz;
            double rho2 = wx * wx + wy * wy + wz * wz;
            double rho = System.Math.Sqrt(rho2);
            // distance from the line of the side, and from the plane of the base
            double side = rho * _cos - a * _sin, beyond = a - _h;
            if (beyond <= 0 && side <= 0) return side > beyond ? side : beyond;
            if (beyond > 0 && rho <= _radius) return beyond;
            // position along the side, from the apex
            double u = a * _cos + rho * _sin;
            if (u <= 0) return System.Math.Sqrt(a * a + rho2);
            if (u < _side) return side;
            double dr = rho - _radius;
            return System.Math.Sqrt(beyond * beyond + dr * dr);
        }

        /// <summary>The least signed distance from the segment to the cone is below r. False if an end has a NaN or an infinity.</summary>
        private readonly bool SegmentWithin(double ax, double ay, double az, double bx, double by, double bz, double r)
        {
            double ex = bx - ax, ey = by - ay, ez = bz - az;
            double q = ex + ey + ez;
            if (!(q - q == 0)) return false;
            double glo = SignedDistance(ax, ay, az), ghi = SignedDistance(bx, by, bz);
            if (glo < r || ghi < r) return true;
            double len = System.Math.Sqrt(ex * ex + ey * ey + ez * ez);
            if (!(len > 0)) return false;

            // The distance is convex along the segment: golden section search for its minimum. It also changes by
            // at most the distance moved, which bounds it from below between two points and ends the search early.
            double lo = 0, hi = 1;
            double t1 = hi - InvPhi * (hi - lo), t2 = lo + InvPhi * (hi - lo);
            double g1 = SignedDistance(ax + t1 * ex, ay + t1 * ey, az + t1 * ez);
            double g2 = SignedDistance(ax + t2 * ex, ay + t2 * ey, az + t2 * ez);
            for (int i = 0; i < MaxSteps; i++)
            {
                if (g1 < r || g2 < r) return true;
                if (!(0.5 * (glo + ghi - (hi - lo) * len) < r)) return false;
                if (g1 < g2)
                {
                    hi = t2; ghi = g2; t2 = t1; g2 = g1;
                    t1 = hi - InvPhi * (hi - lo);
                    g1 = SignedDistance(ax + t1 * ex, ay + t1 * ey, az + t1 * ez);
                }
                else
                {
                    lo = t1; glo = g1; t1 = t2; g1 = g2;
                    t2 = lo + InvPhi * (hi - lo);
                    g2 = SignedDistance(ax + t2 * ex, ay + t2 * ey, az + t2 * ez);
                }
            }
            return false;
        }

        /// <summary>
        /// A point of the plane through p with the normal n that is inside the cone, and strictly inside if the plane
        /// has such points. The plane that holds the axis and the normal cuts the cone in a triangle, and the given plane cuts
        /// that triangle in a segment, about which its cut through the cone is symmetric. The point is the middle of
        /// that segment. False if the plane misses the triangle or meets it in one point.
        /// </summary>
        private readonly bool PlaneWitness(double nx, double ny, double nz, double px, double py, double pz, out double x, out double y, out double z)
        {
            x = y = z = 0;
            // m: the direction of the normal from the axis, or any if the normal is along the axis
            double nd = nx * _dx + ny * _dy + nz * _dz;
            double mx = nx - nd * _dx, my = ny - nd * _dy, mz = nz - nd * _dz;
            double mm = mx * mx + my * my + mz * mz;
            if (mm > 1e-24 * (nx * nx + ny * ny + nz * nz))
            {
                double inv = 1 / System.Math.Sqrt(mm);
                mx *= inv; my *= inv; mz *= inv;
            }
            else { mx = _ex; my = _ey; mz = _ez; }
            // the triangle: the apex A and two opposite points B and C of the rim
            double bx = _px + _h * _dx + _radius * mx, by = _py + _h * _dy + _radius * my, bz = _pz + _h * _dz + _radius * mz;
            double cx = _px + _h * _dx - _radius * mx, cy = _py + _h * _dy - _radius * my, cz = _pz + _h * _dz - _radius * mz;
            double sa = nx * (_px - px) + ny * (_py - py) + nz * (_pz - pz);
            double sb = nx * (bx - px) + ny * (by - py) + nz * (bz - pz);
            double sc = nx * (cx - px) + ny * (cy - py) + nz * (cz - pz);
            int count = 0;
            Cut(_px, _py, _pz, sa, bx, by, bz, sb, ref count, ref x, ref y, ref z);
            Cut(bx, by, bz, sb, cx, cy, cz, sc, ref count, ref x, ref y, ref z);
            Cut(cx, cy, cz, sc, _px, _py, _pz, sa, ref count, ref x, ref y, ref z);
            if (count < 2) return false;
            x /= count; y /= count; z /= count;
            return true;
        }

        /// <summary>Adds the first point if it is on the plane, or the point where the edge from it to the second point crosses the plane.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static void Cut(double x0, double y0, double z0, double s0, double x1, double y1, double z1, double s1,
                                ref int count, ref double x, ref double y, ref double z)
        {
            if (s0 == 0) { x += x0; y += y0; z += z0; count++; }
            else if ((s0 < 0 && s1 > 0) || (s0 > 0 && s1 < 0))
            {
                double t = s0 / (s0 - s1);
                x += x0 + t * (x1 - x0); y += y0 + t * (y1 - y0); z += z0 + t * (z1 - z0);
                count++;
            }
        }

        /// <summary>(e x v) . n: positive if v turns from e the way the normal n turns.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double Turn(double ex, double ey, double ez, double vx, double vy, double vz, double nx, double ny, double nz) =>
            (ey * vz - ez * vy) * nx + (ez * vx - ex * vz) * ny + (ex * vy - ey * vx) * nz;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double Abs(double v) => v < 0 ? -v : v;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double Positive(double v) => v > 0 ? v : 0;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double Min(double a, double b) => a < b ? a : b;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double Max(double a, double b) => a > b ? a : b;
    }
}
