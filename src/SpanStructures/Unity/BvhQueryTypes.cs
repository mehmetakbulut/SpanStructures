using Unity.Collections;
using Unity.Mathematics;

namespace SpanStructures
{
    /// <summary>Input of a closest-hit ray query.</summary>
    public struct BvhRay
    {
        /// <summary>Start of the ray.</summary>
        public double3 Origin;
        /// <summary>Must be normalized.</summary>
        public double3 Direction;
        /// <summary>Hits beyond this distance along the ray are ignored.</summary>
        public double MaxDistance;

        /// <summary>Ray from <paramref name="origin"/>. <paramref name="direction"/> must be normalized.</summary>
        public BvhRay(double3 origin, double3 direction, double maxDistance)
        {
            Origin = origin;
            Direction = direction;
            MaxDistance = maxDistance;
        }

        /// <summary>The ray with its inverse direction, as the trees' ray queries take it; <see cref="MaxDistance"/> is not part of it.</summary>
        public readonly RayQuery ToRayQuery() => new RayQuery(Origin.x, Origin.y, Origin.z, Direction.x, Direction.y, Direction.z);
    }

    /// <summary>Result of a closest-hit ray query or a nearest-neighbor query.</summary>
    public struct BvhHit
    {
        /// <summary>Input index (FlatBvh) or user data (DynamicTree) of the hit, or -1 for none.</summary>
        public int Index;
        /// <summary>Ray: distance along the ray (MaxDistance on a miss). Nearest: distance to the surface, negative inside.</summary>
        public double Distance;
    }

    /// <summary>Writes every hit as an int to the current foreach index of a NativeStream.</summary>
    public struct NativeStreamHitVisitor : IHitVisitor
    {
        /// <summary>Call its BeginForEachIndex before the query and its EndForEachIndex after it.</summary>
        public NativeStream.Writer Writer;

        /// <summary>Writes the hit and continues the query.</summary>
        public bool Hit(int index)
        {
            Writer.Write(index);
            return true;
        }
    }

    /// <summary>Appends every hit to a NativeList.</summary>
    public struct NativeListHitVisitor : IHitVisitor
    {
        /// <summary>The list to append to; it is not cleared.</summary>
        public NativeList<int> Hits;

        /// <summary>Appends the hit and continues the query.</summary>
        public bool Hit(int index)
        {
            Hits.Add(index);
            return true;
        }
    }

    /// <summary>Appends every pair to a NativeList.</summary>
    public struct NativeListPairVisitor : IPairVisitor
    {
        /// <summary>The list to append to; it is not cleared.</summary>
        public NativeList<int2> Pairs;

        /// <summary>Appends the pair as (a, b).</summary>
        public void Pair(int a, int b) => Pairs.Add(new int2(a, b));
    }
}
