using System;

namespace SpanStructures
{
    /// <summary>The primitive types a mixed tree (<see cref="FlatMixedBvh"/>, <see cref="DynamicMixedTree"/>) can hold.</summary>
    public enum PrimitiveType
    {
        /// <summary>A <see cref="Sphere4"/>.</summary>
        Sphere = 0,
        /// <summary>An <see cref="SpanStructures.Aabb"/>.</summary>
        Aabb = 1,
        /// <summary>A <see cref="SpanStructures.Capsule"/>.</summary>
        Capsule = 2,
        /// <summary>A <see cref="SpanStructures.Triangle"/>.</summary>
        Triangle = 3,
        /// <summary>An <see cref="SpanStructures.Obb"/>.</summary>
        Obb = 4,
    }

    /// <summary>
    /// Names one primitive of a <see cref="FlatMixedBvh"/>: its type, and its index in the input of that type. Queries
    /// report it as an int, <see cref="Value"/>; convert that back with <c>(PrimitiveId)hit</c>. Values order by type, in
    /// the order of <see cref="PrimitiveType"/>, then by index, and the value of a sphere is its index.
    /// </summary>
    public readonly struct PrimitiveId : IEquatable<PrimitiveId>
    {
        private const int IndexBits = 28;
        /// <summary>Most primitives of one type a mixed tree can hold: 2^28.</summary>
        public const int MaxCountPerType = 1 << IndexBits;

        /// <summary>The type and the index in one number; negative for "no hit".</summary>
        public readonly int Value;

        /// <summary>The id with the given <see cref="Value"/>.</summary>
        public PrimitiveId(int value) { Value = value; }

        /// <summary>The id of element <paramref name="index"/> of the input of type <paramref name="type"/>.</summary>
        public PrimitiveId(PrimitiveType type, int index) { Value = (int)type << IndexBits | index; }

        /// <summary>False for the -1 that a ray cast or nearest query returns when it finds nothing.</summary>
        public bool IsValid => Value >= 0;
        /// <summary>The primitive's type. Only meaningful if <see cref="IsValid"/>.</summary>
        public PrimitiveType Type => (PrimitiveType)(Value >> IndexBits);
        /// <summary>The primitive's index in the input of its type. Only meaningful if <see cref="IsValid"/>.</summary>
        public int Index => Value & (MaxCountPerType - 1);

        /// <summary>The id a query reported as <paramref name="value"/>.</summary>
        public static explicit operator PrimitiveId(int value) => new PrimitiveId(value);

        /// <inheritdoc/>
        public bool Equals(PrimitiveId other) => Value == other.Value;
        /// <inheritdoc/>
        public override bool Equals(object obj) => obj is PrimitiveId other && Equals(other);
        /// <inheritdoc/>
        public override int GetHashCode() => Value;
        /// <summary>True if both name the same primitive.</summary>
        public static bool operator ==(PrimitiveId a, PrimitiveId b) => a.Value == b.Value;
        /// <summary>True if they name different primitives.</summary>
        public static bool operator !=(PrimitiveId a, PrimitiveId b) => a.Value != b.Value;
        /// <summary>The type and index, or "none".</summary>
        public override string ToString() => IsValid ? $"{Type} {Index}" : "none";
    }
}
