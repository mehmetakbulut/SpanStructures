using System.Runtime.CompilerServices;

namespace SpanStructures
{
    /// <summary>
    /// How <see cref="ShapeOps{TShape, TLayout}"/> reads a shape: a struct with a type tag and room for some of the primitive
    /// types. <see cref="Shape"/> and its smaller relatives have one each. Implement it on a struct without fields, to give
    /// <see cref="ShapeOps{TShape, TLayout}"/> a shape of your own, such as one that also carries an id.
    /// </summary>
    public interface IShapeLayout<TShape> where TShape : unmanaged
    {
        /// <summary>
        /// Whether the shape has room for <paramref name="type"/>. Must depend on <paramref name="type"/> alone, so that the
        /// compiler can remove the code of the types the shape cannot hold.
        /// </summary>
        bool Has(ShapeType type);
        /// <summary>The primitive <paramref name="shape"/> holds.</summary>
        ShapeType Type(in TShape shape);
        /// <summary>The sphere. Only called if <see cref="Has"/> is true for <see cref="ShapeType.Sphere"/>; otherwise return <see cref="AbsentPrimitive.Sphere"/>.</summary>
        ref readonly Sphere4 Sphere(in TShape shape);
        /// <summary>The box. Only called if <see cref="Has"/> is true for <see cref="ShapeType.Aabb"/>; otherwise return <see cref="AbsentPrimitive.Aabb"/>.</summary>
        ref readonly Aabb Aabb(in TShape shape);
        /// <summary>The capsule. Only called if <see cref="Has"/> is true for <see cref="ShapeType.Capsule"/>; otherwise return <see cref="AbsentPrimitive.Capsule"/>.</summary>
        ref readonly Capsule Capsule(in TShape shape);
        /// <summary>The triangle. Only called if <see cref="Has"/> is true for <see cref="ShapeType.Triangle"/>; otherwise return <see cref="AbsentPrimitive.Triangle"/>.</summary>
        ref readonly Triangle Triangle(in TShape shape);
        /// <summary>The oriented box. Only called if <see cref="Has"/> is true for <see cref="ShapeType.Obb"/>; otherwise return <see cref="AbsentPrimitive.Obb"/>.</summary>
        ref readonly Obb Obb(in TShape shape);
    }

    /// <summary>What an <see cref="IShapeLayout{TShape}"/> returns for the types its shape has no room for. Never read.</summary>
    public static class AbsentPrimitive
    {
        /// <summary>Placeholder for a layout without <see cref="ShapeType.Sphere"/>.</summary>
        public static readonly Sphere4 Sphere = default;
        /// <summary>Placeholder for a layout without <see cref="ShapeType.Aabb"/>.</summary>
        public static readonly Aabb Aabb = default;
        /// <summary>Placeholder for a layout without <see cref="ShapeType.Capsule"/>.</summary>
        public static readonly Capsule Capsule = default;
        /// <summary>Placeholder for a layout without <see cref="ShapeType.Triangle"/>.</summary>
        public static readonly Triangle Triangle = default;
        /// <summary>Placeholder for a layout without <see cref="ShapeType.Obb"/>.</summary>
        public static readonly Obb Obb = default;
    }

    /// <summary>The layout of <see cref="Shape56"/>.</summary>
    public struct Shape56Layout : IShapeLayout<Shape56>
    {
        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool Has(ShapeType type) =>
            type == ShapeType.Sphere || type == ShapeType.Aabb;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ShapeType Type(in Shape56 shape) => shape.Type;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ref readonly Sphere4 Sphere(in Shape56 shape) => ref shape.Sphere;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ref readonly Aabb Aabb(in Shape56 shape) => ref shape.Aabb;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ref readonly Capsule Capsule(in Shape56 shape) => ref AbsentPrimitive.Capsule;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ref readonly Triangle Triangle(in Shape56 shape) => ref AbsentPrimitive.Triangle;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ref readonly Obb Obb(in Shape56 shape) => ref AbsentPrimitive.Obb;
    }

    /// <summary>The layout of <see cref="Shape72"/>.</summary>
    public struct Shape72Layout : IShapeLayout<Shape72>
    {
        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool Has(ShapeType type) =>
            type == ShapeType.Sphere || type == ShapeType.Aabb || type == ShapeType.Capsule;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ShapeType Type(in Shape72 shape) => shape.Type;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ref readonly Sphere4 Sphere(in Shape72 shape) => ref shape.Sphere;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ref readonly Aabb Aabb(in Shape72 shape) => ref shape.Aabb;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ref readonly Capsule Capsule(in Shape72 shape) => ref shape.Capsule;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ref readonly Triangle Triangle(in Shape72 shape) => ref AbsentPrimitive.Triangle;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ref readonly Obb Obb(in Shape72 shape) => ref AbsentPrimitive.Obb;
    }

    /// <summary>The layout of <see cref="Shape80"/>.</summary>
    public struct Shape80Layout : IShapeLayout<Shape80>
    {
        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool Has(ShapeType type) =>
            type == ShapeType.Sphere || type == ShapeType.Aabb || type == ShapeType.Capsule || type == ShapeType.Triangle;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ShapeType Type(in Shape80 shape) => shape.Type;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ref readonly Sphere4 Sphere(in Shape80 shape) => ref shape.Sphere;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ref readonly Aabb Aabb(in Shape80 shape) => ref shape.Aabb;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ref readonly Capsule Capsule(in Shape80 shape) => ref shape.Capsule;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ref readonly Triangle Triangle(in Shape80 shape) => ref shape.Triangle;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ref readonly Obb Obb(in Shape80 shape) => ref AbsentPrimitive.Obb;
    }

    /// <summary>The layout of <see cref="Shape"/>.</summary>
    public struct ShapeLayout : IShapeLayout<Shape>
    {
        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool Has(ShapeType type) =>
            type == ShapeType.Sphere || type == ShapeType.Aabb || type == ShapeType.Capsule || type == ShapeType.Triangle || type == ShapeType.Obb;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ShapeType Type(in Shape shape) => shape.Type;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ref readonly Sphere4 Sphere(in Shape shape) => ref shape.Sphere;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ref readonly Aabb Aabb(in Shape shape) => ref shape.Aabb;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ref readonly Capsule Capsule(in Shape shape) => ref shape.Capsule;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ref readonly Triangle Triangle(in Shape shape) => ref shape.Triangle;

        /// <inheritdoc/>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ref readonly Obb Obb(in Shape shape) => ref shape.Obb;
    }
}
