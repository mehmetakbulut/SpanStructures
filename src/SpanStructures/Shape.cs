using System.Runtime.InteropServices;

namespace SpanStructures
{
    /// <summary>Which primitive a shape (<see cref="Shape"/>, <see cref="Shape56"/>, <see cref="Shape72"/> or <see cref="Shape80"/>) holds.</summary>
    public enum ShapeType
    {
        /// <summary>No primitive: matches nothing. The tag of a default shape.</summary>
        None = 0,
        /// <summary>A <see cref="Sphere4"/>.</summary>
        Sphere = 1,
        /// <summary>A <see cref="Aabb"/>.</summary>
        Aabb = 2,
        /// <summary>A <see cref="Capsule"/>.</summary>
        Capsule = 3,
        /// <summary>A <see cref="Triangle"/>.</summary>
        Triangle = 4,
        /// <summary>An <see cref="Obb"/>.</summary>
        Obb = 5,
    }

    /// <summary>
    /// A sphere or axis-aligned box, so that one tree can hold both: use <c>ShapeOps&lt;Shape56, Shape56Layout&gt;</c>.
    /// Only the primitive specified by <see cref="Type"/> is valid. Creating a shape from a primitive, with a constructor or
    /// a conversion, sets <see cref="Type"/>; setting a primitive field directly does not. A shape with another
    /// <see cref="Type"/>, such as <see cref="ShapeType.None"/>, is empty: no query or pair reports it.
    /// 56 bytes: <see cref="Type"/>, then the primitives in the same 48 bytes.
    /// </summary>
    [StructLayout(LayoutKind.Explicit, Size = 56)]
    public struct Shape56
    {
        /// <summary>The primitive this shape holds.</summary>
        [FieldOffset(0)] public ShapeType Type;
        /// <summary>The sphere, when <see cref="Type"/> is <see cref="ShapeType.Sphere"/>.</summary>
        [FieldOffset(8)] public Sphere4 Sphere;
        /// <summary>The box, when <see cref="Type"/> is <see cref="ShapeType.Aabb"/>.</summary>
        [FieldOffset(8)] public Aabb Aabb;

        /// <summary>A shape holding <paramref name="sphere"/>.</summary>
        public Shape56(in Sphere4 sphere) { this = default; Type = ShapeType.Sphere; Sphere = sphere; }

        /// <summary>A shape holding <paramref name="box"/>.</summary>
        public Shape56(in Aabb box) { this = default; Type = ShapeType.Aabb; Aabb = box; }

        /// <summary>A shape holding <paramref name="sphere"/>.</summary>
        public static implicit operator Shape56(in Sphere4 sphere) => new Shape56(sphere);

        /// <summary>A shape holding <paramref name="box"/>.</summary>
        public static implicit operator Shape56(in Aabb box) => new Shape56(box);
    }

    /// <summary>
    /// A sphere, axis-aligned box or capsule, so that one tree can hold all three: use <c>ShapeOps&lt;Shape72, Shape72Layout&gt;</c>.
    /// Only the primitive specified by <see cref="Type"/> is valid. Creating a shape from a primitive, with a constructor or
    /// a conversion, sets <see cref="Type"/>; setting a primitive field directly does not. A shape with another
    /// <see cref="Type"/>, such as <see cref="ShapeType.None"/>, is empty: no query or pair reports it.
    /// 72 bytes: <see cref="Type"/>, then the primitives in the same 64 bytes.
    /// </summary>
    [StructLayout(LayoutKind.Explicit, Size = 72)]
    public struct Shape72
    {
        /// <summary>The primitive this shape holds.</summary>
        [FieldOffset(0)] public ShapeType Type;
        /// <summary>The sphere, when <see cref="Type"/> is <see cref="ShapeType.Sphere"/>.</summary>
        [FieldOffset(8)] public Sphere4 Sphere;
        /// <summary>The box, when <see cref="Type"/> is <see cref="ShapeType.Aabb"/>.</summary>
        [FieldOffset(8)] public Aabb Aabb;
        /// <summary>The capsule, when <see cref="Type"/> is <see cref="ShapeType.Capsule"/>.</summary>
        [FieldOffset(8)] public Capsule Capsule;

        /// <summary>A shape holding <paramref name="sphere"/>.</summary>
        public Shape72(in Sphere4 sphere) { this = default; Type = ShapeType.Sphere; Sphere = sphere; }

        /// <summary>A shape holding <paramref name="box"/>.</summary>
        public Shape72(in Aabb box) { this = default; Type = ShapeType.Aabb; Aabb = box; }

        /// <summary>A shape holding <paramref name="capsule"/>.</summary>
        public Shape72(in Capsule capsule) { this = default; Type = ShapeType.Capsule; Capsule = capsule; }

        /// <summary>A shape holding <paramref name="sphere"/>.</summary>
        public static implicit operator Shape72(in Sphere4 sphere) => new Shape72(sphere);

        /// <summary>A shape holding <paramref name="box"/>.</summary>
        public static implicit operator Shape72(in Aabb box) => new Shape72(box);

        /// <summary>A shape holding <paramref name="capsule"/>.</summary>
        public static implicit operator Shape72(in Capsule capsule) => new Shape72(capsule);
    }

    /// <summary>
    /// A sphere, axis-aligned box, capsule or triangle, so that one tree can hold all four: use <c>ShapeOps&lt;Shape80, Shape80Layout&gt;</c>.
    /// Only the primitive specified by <see cref="Type"/> is valid. Creating a shape from a primitive, with a constructor or
    /// a conversion, sets <see cref="Type"/>; setting a primitive field directly does not. A shape with another
    /// <see cref="Type"/>, such as <see cref="ShapeType.None"/>, is empty: no query or pair reports it.
    /// 80 bytes: <see cref="Type"/>, then the primitives in the same 72 bytes.
    /// </summary>
    [StructLayout(LayoutKind.Explicit, Size = 80)]
    public struct Shape80
    {
        /// <summary>The primitive this shape holds.</summary>
        [FieldOffset(0)] public ShapeType Type;
        /// <summary>The sphere, when <see cref="Type"/> is <see cref="ShapeType.Sphere"/>.</summary>
        [FieldOffset(8)] public Sphere4 Sphere;
        /// <summary>The box, when <see cref="Type"/> is <see cref="ShapeType.Aabb"/>.</summary>
        [FieldOffset(8)] public Aabb Aabb;
        /// <summary>The capsule, when <see cref="Type"/> is <see cref="ShapeType.Capsule"/>.</summary>
        [FieldOffset(8)] public Capsule Capsule;
        /// <summary>The triangle, when <see cref="Type"/> is <see cref="ShapeType.Triangle"/>.</summary>
        [FieldOffset(8)] public Triangle Triangle;

        /// <summary>A shape holding <paramref name="sphere"/>.</summary>
        public Shape80(in Sphere4 sphere) { this = default; Type = ShapeType.Sphere; Sphere = sphere; }

        /// <summary>A shape holding <paramref name="box"/>.</summary>
        public Shape80(in Aabb box) { this = default; Type = ShapeType.Aabb; Aabb = box; }

        /// <summary>A shape holding <paramref name="capsule"/>.</summary>
        public Shape80(in Capsule capsule) { this = default; Type = ShapeType.Capsule; Capsule = capsule; }

        /// <summary>A shape holding <paramref name="triangle"/>.</summary>
        public Shape80(in Triangle triangle) { this = default; Type = ShapeType.Triangle; Triangle = triangle; }

        /// <summary>A shape holding <paramref name="sphere"/>.</summary>
        public static implicit operator Shape80(in Sphere4 sphere) => new Shape80(sphere);

        /// <summary>A shape holding <paramref name="box"/>.</summary>
        public static implicit operator Shape80(in Aabb box) => new Shape80(box);

        /// <summary>A shape holding <paramref name="capsule"/>.</summary>
        public static implicit operator Shape80(in Capsule capsule) => new Shape80(capsule);

        /// <summary>A shape holding <paramref name="triangle"/>.</summary>
        public static implicit operator Shape80(in Triangle triangle) => new Shape80(triangle);
    }

    /// <summary>
    /// A sphere, axis-aligned box, oriented box, capsule or triangle, so that one tree can hold all five: use <c>ShapeOps&lt;Shape, ShapeLayout&gt;</c>.
    /// A scene without oriented boxes fits in the smaller <see cref="Shape80"/>, <see cref="Shape72"/> or <see cref="Shape56"/>.
    /// Only the primitive specified by <see cref="Type"/> is valid. Creating a shape from a primitive, with a constructor or
    /// a conversion, sets <see cref="Type"/>; setting a primitive field directly does not. A shape with another
    /// <see cref="Type"/>, such as <see cref="ShapeType.None"/>, is empty: no query or pair reports it.
    /// 104 bytes: <see cref="Type"/>, then the primitives in the same 96 bytes.
    /// </summary>
    [StructLayout(LayoutKind.Explicit, Size = 104)]
    public struct Shape
    {
        /// <summary>The primitive this shape holds.</summary>
        [FieldOffset(0)] public ShapeType Type;
        /// <summary>The sphere, when <see cref="Type"/> is <see cref="ShapeType.Sphere"/>.</summary>
        [FieldOffset(8)] public Sphere4 Sphere;
        /// <summary>The box, when <see cref="Type"/> is <see cref="ShapeType.Aabb"/>.</summary>
        [FieldOffset(8)] public Aabb Aabb;
        /// <summary>The capsule, when <see cref="Type"/> is <see cref="ShapeType.Capsule"/>.</summary>
        [FieldOffset(8)] public Capsule Capsule;
        /// <summary>The triangle, when <see cref="Type"/> is <see cref="ShapeType.Triangle"/>.</summary>
        [FieldOffset(8)] public Triangle Triangle;
        /// <summary>The oriented box, when <see cref="Type"/> is <see cref="ShapeType.Obb"/>.</summary>
        [FieldOffset(8)] public Obb Obb;

        /// <summary>A shape holding <paramref name="sphere"/>.</summary>
        public Shape(in Sphere4 sphere) { this = default; Type = ShapeType.Sphere; Sphere = sphere; }

        /// <summary>A shape holding <paramref name="box"/>.</summary>
        public Shape(in Aabb box) { this = default; Type = ShapeType.Aabb; Aabb = box; }

        /// <summary>A shape holding <paramref name="capsule"/>.</summary>
        public Shape(in Capsule capsule) { this = default; Type = ShapeType.Capsule; Capsule = capsule; }

        /// <summary>A shape holding <paramref name="triangle"/>.</summary>
        public Shape(in Triangle triangle) { this = default; Type = ShapeType.Triangle; Triangle = triangle; }

        /// <summary>A shape holding <paramref name="box"/>.</summary>
        public Shape(in Obb box) { this = default; Type = ShapeType.Obb; Obb = box; }

        /// <summary>A shape holding <paramref name="sphere"/>.</summary>
        public static implicit operator Shape(in Sphere4 sphere) => new Shape(sphere);

        /// <summary>A shape holding <paramref name="box"/>.</summary>
        public static implicit operator Shape(in Aabb box) => new Shape(box);

        /// <summary>A shape holding <paramref name="capsule"/>.</summary>
        public static implicit operator Shape(in Capsule capsule) => new Shape(capsule);

        /// <summary>A shape holding <paramref name="triangle"/>.</summary>
        public static implicit operator Shape(in Triangle triangle) => new Shape(triangle);

        /// <summary>A shape holding <paramref name="box"/>.</summary>
        public static implicit operator Shape(in Obb box) => new Shape(box);
    }
}
