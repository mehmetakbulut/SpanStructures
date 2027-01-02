using System.Runtime.CompilerServices;

namespace SpanStructures
{
    /// <summary>
    /// A ready-made <see cref="IVolumeQuery{T}"/>: the volume is a primitive of the tree's own type. <c>Query</c>
    /// then visits what overlaps <see cref="Primitive"/> by the pair test of <typeparamref name="TOps"/>, so it follows
    /// that type's rules: touching is no overlap, and an invalid primitive matches nothing.
    /// <para>
    /// With <see cref="Shape"/> and <see cref="ShapeOps{TShape, TLayout}"/> the volume can be a sphere, an axis-aligned
    /// box, an oriented box or a capsule over a mixed scene. A <see cref="Triangle"/> volume reports no triangles, because two triangles never overlap.
    /// </para>
    /// </summary>
    public struct PrimitiveVolume<T, TOps> : IVolumeQuery<T> where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        /// <summary>The primitive that is the volume.</summary>
        public T Primitive;
        /// <summary>The primitive geometry. Ops with context need the tree's own value, such as <c>tree.Ops</c>.</summary>
        public TOps Ops;

        /// <summary>The volume <paramref name="primitive"/>, tested with <paramref name="ops"/>.</summary>
        public PrimitiveVolume(in T primitive, TOps ops = default)
        {
            Primitive = primitive;
            Ops = ops;
        }

        /// <summary><see cref="IPrimitiveOps{T}.MayOverlap"/> of the primitive and the node box.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool MayOverlap(in Box3 nodeBox) => Ops.MayOverlap(Primitive, nodeBox);

        /// <summary><see cref="IPrimitiveOps{T}.Overlaps"/> of the item and the primitive.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool Overlaps(in T item) => Ops.Overlaps(item, Primitive);
    }
}
