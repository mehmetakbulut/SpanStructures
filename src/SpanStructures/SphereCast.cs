using System.Runtime.CompilerServices;

namespace SpanStructures
{
    /// <summary>
    /// A sphere of radius <see cref="R"/> moving along a normalized ray, for <c>CastClosest</c> and <c>CastAny</c> on a
    /// tree of any built-in primitive. A hit distance is how far the center travels before the sphere touches the
    /// primitive, by the primitive's <c>SweepSphere</c>. With R = 0 the cast gives the results of the ray cast. A
    /// negative or NaN R hits nothing.
    /// <para>
    /// For a primitive type of your own, implement <see cref="ICastQuery{T}"/> with this struct's <see cref="Enter"/>
    /// and your exact test.
    /// </para>
    /// </summary>
    public struct SphereCast : ICastQuery<Sphere4>, ICastQuery<Aabb>, ICastQuery<Capsule>, ICastQuery<Triangle>, ICastQuery<Shape>
    {
        /// <summary>Path of the center. The direction must be normalized.</summary>
        public RayQuery Ray;
        /// <summary>Radius of the moving sphere.</summary>
        public double R;

        /// <summary>A sphere of radius <paramref name="r"/> whose center moves along <paramref name="ray"/>.</summary>
        public SphereCast(in RayQuery ray, double r) { Ray = ray; R = r; }

        /// <summary>A sphere of radius <paramref name="r"/> that starts at (ox, oy, oz) and moves along the normalized direction (dx, dy, dz).</summary>
        public SphereCast(double ox, double oy, double oz, double dx, double dy, double dz, double r)
        {
            Ray = new RayQuery(ox, oy, oz, dx, dy, dz);
            R = r;
        }

        /// <summary>
        /// Where the ray enters the node box grown by R on every side. R is widened by <see cref="FlatBvh.Slack"/>, so
        /// a primitive whose exact test rounds just outside its grown box is still found.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public double Enter(in Box3 nodeBox, double tMax)
        {
            double r = R * FlatBvh.Slack;
            Box3 grown;
            grown.MinX = nodeBox.MinX - r; grown.MinY = nodeBox.MinY - r; grown.MinZ = nodeBox.MinZ - r;
            grown.MaxX = nodeBox.MaxX + r; grown.MaxY = nodeBox.MaxY + r; grown.MaxZ = nodeBox.MaxZ + r;
            return grown.RayEnter(Ray.OX, Ray.OY, Ray.OZ, Ray.IX, Ray.IY, Ray.IZ, tMax);
        }

        /// <inheritdoc cref="Sphere4.SweepSphere"/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public double Hit(in Sphere4 item) => item.SweepSphere(Ray, R);

        /// <inheritdoc cref="Aabb.SweepSphere"/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public double Hit(in Aabb item) => item.SweepSphere(Ray, R);

        /// <inheritdoc cref="Capsule.SweepSphere"/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public double Hit(in Capsule item) => item.SweepSphere(Ray, R);

        /// <inheritdoc cref="Triangle.SweepSphere"/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public double Hit(in Triangle item) => item.SweepSphere(Ray, R);

        /// <summary>The test of the primitive the shape holds; +inf for an empty shape.</summary>
        public double Hit(in Shape item)
        {
            switch (item.Type)
            {
                case ShapeType.Sphere: return item.Sphere.SweepSphere(Ray, R);
                case ShapeType.Aabb: return item.Aabb.SweepSphere(Ray, R);
                case ShapeType.Capsule: return item.Capsule.SweepSphere(Ray, R);
                case ShapeType.Triangle: return item.Triangle.SweepSphere(Ray, R);
                default: return double.PositiveInfinity;
            }
        }
    }
}
