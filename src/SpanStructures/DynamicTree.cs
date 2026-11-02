// Parts of this file are a C# port of b2DynamicTree from Box2D v2.4 (https://github.com/erincatto/box2d),
// Copyright (c) 2019 Erin Catto, MIT License. See THIRD-PARTY-NOTICES.md.

using System;
using System.Runtime.CompilerServices;

namespace SpanStructures
{
    /// <summary>Node of a <see cref="DynamicTree"/>, 64 bytes.</summary>
    public struct DynamicTreeNode
    {
        /// <summary>Fat box for leaves.</summary>
        public Box3 Box;
        /// <summary>Parent index; next free node while on the free list.</summary>
        public int Parent;
        /// <summary>Null for leaves.</summary>
        public int Child1;
        /// <summary>Second child; user data for leaves.</summary>
        public int Child2;
        /// <summary>0 for leaves, -1 for free nodes.</summary>
        public int Height;
    }

    /// <summary>Header of a <see cref="DynamicTree"/>; lives next to the node storage.</summary>
    public struct DynamicTreeState
    {
        public int Root;
        public int Free;
        public int NodeCount;
        public int ProxyCount;
        public int Capacity;
        /// <summary>Fat-box margin = MarginAbsolute + MarginRelative * radius.</summary>
        public double MarginAbsolute;
        public double MarginRelative;
    }

    /// <summary>
    /// Incremental AABB tree (b2DynamicTree design): fat leaves, SAH insertion with inheritance cost and AVL
    /// rotations. Static and allocation-free over caller-owned spans; the caller grows storage when
    /// <see cref="NeedsCapacity"/> says so and then calls <see cref="Grow"/>.
    /// Proxy ids are node indices and stay valid until the proxy is destroyed. Methods that take an id need a live
    /// proxy (<see cref="IsProxy"/>). Spheres must be finite: a NaN coordinate, or an infinite radius with
    /// <see cref="DynamicTreeState.MarginRelative"/> 0, gives a NaN box that hides other proxies from queries.
    /// </summary>
    public static class DynamicTree
    {
        public const int Null = -1;
        public const int StackSize = 128;

        public static void Initialize(ref DynamicTreeState s, Span<DynamicTreeNode> nodes, double marginAbsolute = 0, double marginRelative = 0)
        {
            s = default;
            s.Root = Null;
            s.Free = Null;
            s.MarginAbsolute = marginAbsolute;
            s.MarginRelative = marginRelative;
            Grow(ref s, nodes);
        }

        /// <summary>True if inserting <paramref name="proxies"/> more proxies needs more storage than <see cref="DynamicTreeState.Capacity"/>.</summary>
        public static bool NeedsCapacity(in DynamicTreeState s, int proxies = 1) => s.NodeCount + 2 * proxies > s.Capacity;

        /// <summary>Links storage beyond the current capacity into the free list; <paramref name="nodes"/> must keep existing contents.</summary>
        public static void Grow(ref DynamicTreeState s, Span<DynamicTreeNode> nodes)
        {
            for (int i = nodes.Length - 1; i >= s.Capacity; i--)
            {
                nodes[i].Parent = s.Free;
                nodes[i].Height = -1;
                s.Free = i;
            }
            if (nodes.Length > s.Capacity) s.Capacity = nodes.Length;
        }

        private static int Allocate(ref DynamicTreeState s, Span<DynamicTreeNode> nodes)
        {
            int id = s.Free;
            s.Free = nodes[id].Parent;
            nodes[id].Parent = Null;
            nodes[id].Child1 = Null;
            nodes[id].Child2 = Null;
            nodes[id].Height = 0;
            s.NodeCount++;
            return id;
        }

        private static void Release(ref DynamicTreeState s, Span<DynamicTreeNode> nodes, int id)
        {
            nodes[id].Parent = s.Free;
            nodes[id].Height = -1;
            s.Free = id;
            s.NodeCount--;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static Box3 Fat(in DynamicTreeState s, in Sphere4 sp) =>
            Box3.FromSphere(sp.X, sp.Y, sp.Z, sp.R + s.MarginAbsolute + s.MarginRelative * sp.R);

        /// <summary>Inserts a proxy and returns its id, or Null if capacity is insufficient.</summary>
        public static int CreateProxy(ref DynamicTreeState s, Span<DynamicTreeNode> nodes, Span<Sphere4> spheres, in Sphere4 sphere, int userData)
        {
            if (NeedsCapacity(s)) return Null;
            int id = Allocate(ref s, nodes);
            spheres[id] = sphere;
            nodes[id].Box = Fat(s, sphere);
            nodes[id].Child2 = userData;
            InsertLeaf(ref s, nodes, id);
            s.ProxyCount++;
            return id;
        }

        public static void DestroyProxy(ref DynamicTreeState s, Span<DynamicTreeNode> nodes, int id)
        {
            RemoveLeaf(ref s, nodes, id);
            Release(ref s, nodes, id);
            s.ProxyCount--;
        }

        /// <summary>Updates the exact sphere; reinserts only if it left its fat box. Returns true if it reinserted.</summary>
        public static bool MoveProxy(ref DynamicTreeState s, Span<DynamicTreeNode> nodes, Span<Sphere4> spheres, int id, in Sphere4 sphere)
        {
            spheres[id] = sphere;
            if (nodes[id].Box.Contains(Box3.FromSphere(sphere.X, sphere.Y, sphere.Z, sphere.R))) return false;
            RemoveLeaf(ref s, nodes, id);
            nodes[id].Box = Fat(s, sphere);
            InsertLeaf(ref s, nodes, id);
            return true;
        }

        public static int GetUserData(ReadOnlySpan<DynamicTreeNode> nodes, int id) => nodes[id].Child2;

        private static void InsertLeaf(ref DynamicTreeState s, Span<DynamicTreeNode> nodes, int leaf)
        {
            if (s.Root == Null)
            {
                s.Root = leaf;
                nodes[leaf].Parent = Null;
                return;
            }

            var leafBox = nodes[leaf].Box;
            int index = s.Root;
            while (nodes[index].Child1 != Null)
            {
                int c1 = nodes[index].Child1, c2 = nodes[index].Child2;
                double area = nodes[index].Box.HalfArea();
                double combined = Box3.Union(nodes[index].Box, leafBox).HalfArea();
                double cost = 2 * combined;
                double inheritance = 2 * (combined - area);
                double cost1 = Box3.Union(leafBox, nodes[c1].Box).HalfArea() + inheritance;
                if (nodes[c1].Child1 != Null) cost1 -= nodes[c1].Box.HalfArea();
                double cost2 = Box3.Union(leafBox, nodes[c2].Box).HalfArea() + inheritance;
                if (nodes[c2].Child1 != Null) cost2 -= nodes[c2].Box.HalfArea();
                if (cost < cost1 && cost < cost2) break;
                index = cost1 < cost2 ? c1 : c2;
            }

            int sibling = index;
            int oldParent = nodes[sibling].Parent;
            int newParent = Allocate(ref s, nodes);
            nodes[newParent].Parent = oldParent;
            nodes[newParent].Box = Box3.Union(leafBox, nodes[sibling].Box);
            nodes[newParent].Height = nodes[sibling].Height + 1;
            nodes[newParent].Child1 = sibling;
            nodes[newParent].Child2 = leaf;
            nodes[sibling].Parent = newParent;
            nodes[leaf].Parent = newParent;
            if (oldParent == Null) s.Root = newParent;
            else if (nodes[oldParent].Child1 == sibling) nodes[oldParent].Child1 = newParent;
            else nodes[oldParent].Child2 = newParent;

            FixUpwards(ref s, nodes, newParent);
        }

        private static void RemoveLeaf(ref DynamicTreeState s, Span<DynamicTreeNode> nodes, int leaf)
        {
            if (leaf == s.Root) { s.Root = Null; return; }
            int parent = nodes[leaf].Parent;
            int grand = nodes[parent].Parent;
            int sibling = nodes[parent].Child1 == leaf ? nodes[parent].Child2 : nodes[parent].Child1;
            if (grand != Null)
            {
                if (nodes[grand].Child1 == parent) nodes[grand].Child1 = sibling;
                else nodes[grand].Child2 = sibling;
                nodes[sibling].Parent = grand;
                Release(ref s, nodes, parent);
                FixUpwards(ref s, nodes, grand);
            }
            else
            {
                s.Root = sibling;
                nodes[sibling].Parent = Null;
                Release(ref s, nodes, parent);
            }
        }

        private static void FixUpwards(ref DynamicTreeState s, Span<DynamicTreeNode> nodes, int index)
        {
            while (index != Null)
            {
                index = Balance(ref s, nodes, index);
                int c1 = nodes[index].Child1, c2 = nodes[index].Child2;
                nodes[index].Height = 1 + System.Math.Max(nodes[c1].Height, nodes[c2].Height);
                nodes[index].Box = Box3.Union(nodes[c1].Box, nodes[c2].Box);
                index = nodes[index].Parent;
            }
        }

        private static int Balance(ref DynamicTreeState s, Span<DynamicTreeNode> nodes, int iA)
        {
            ref var A = ref nodes[iA];
            if (A.Child1 == Null || A.Height < 2) return iA;
            int iB = A.Child1, iC = A.Child2;
            ref var B = ref nodes[iB];
            ref var C = ref nodes[iC];
            int balance = C.Height - B.Height;

            if (balance > 1)
            {
                int iF = C.Child1, iG = C.Child2;
                ref var F = ref nodes[iF];
                ref var G = ref nodes[iG];
                C.Child1 = iA;
                C.Parent = A.Parent;
                A.Parent = iC;
                if (C.Parent == Null) s.Root = iC;
                else if (nodes[C.Parent].Child1 == iA) nodes[C.Parent].Child1 = iC;
                else nodes[C.Parent].Child2 = iC;
                if (F.Height > G.Height)
                {
                    C.Child2 = iF; A.Child2 = iG; G.Parent = iA;
                    A.Box = Box3.Union(B.Box, G.Box); C.Box = Box3.Union(A.Box, F.Box);
                    A.Height = 1 + System.Math.Max(B.Height, G.Height); C.Height = 1 + System.Math.Max(A.Height, F.Height);
                }
                else
                {
                    C.Child2 = iG; A.Child2 = iF; F.Parent = iA;
                    A.Box = Box3.Union(B.Box, F.Box); C.Box = Box3.Union(A.Box, G.Box);
                    A.Height = 1 + System.Math.Max(B.Height, F.Height); C.Height = 1 + System.Math.Max(A.Height, G.Height);
                }
                return iC;
            }

            if (balance < -1)
            {
                int iD = B.Child1, iE = B.Child2;
                ref var D = ref nodes[iD];
                ref var E = ref nodes[iE];
                B.Child1 = iA;
                B.Parent = A.Parent;
                A.Parent = iB;
                if (B.Parent == Null) s.Root = iB;
                else if (nodes[B.Parent].Child1 == iA) nodes[B.Parent].Child1 = iB;
                else nodes[B.Parent].Child2 = iB;
                if (D.Height > E.Height)
                {
                    B.Child2 = iD; A.Child1 = iE; E.Parent = iA;
                    A.Box = Box3.Union(C.Box, E.Box); B.Box = Box3.Union(A.Box, D.Box);
                    A.Height = 1 + System.Math.Max(C.Height, E.Height); B.Height = 1 + System.Math.Max(A.Height, D.Height);
                }
                else
                {
                    B.Child2 = iE; A.Child1 = iD; D.Parent = iA;
                    A.Box = Box3.Union(C.Box, D.Box); B.Box = Box3.Union(A.Box, E.Box);
                    A.Height = 1 + System.Math.Max(C.Height, D.Height); B.Height = 1 + System.Math.Max(A.Height, E.Height);
                }
                return iB;
            }
            return iA;
        }

        /// <summary>Visits the user data of every proxy whose sphere overlaps the query sphere (strict).</summary>
        public static void QuerySphere<TV>(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<Sphere4> spheres,
                                           double x, double y, double z, double r, ref TV visitor) where TV : struct, IHitVisitor
        {
            if (s.Root == Null) return;
            Span<int> stack = stackalloc int[StackSize];
            int sp = 0;
            stack[sp++] = s.Root;
            while (sp > 0)
            {
                int id = stack[--sp];
                ref readonly var n = ref nodes[id];
                if (!n.Box.OverlapsSphere(x, y, z, r)) continue;
                if (n.Child1 == Null)
                {
                    if (spheres[id].OverlapsSphere(x, y, z, r) && !visitor.Hit(n.Child2)) return;
                }
                else
                {
                    stack[sp++] = n.Child1;
                    stack[sp++] = n.Child2;
                }
            }
        }

        public static void QueryPoint<TV>(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<Sphere4> spheres,
                                          double x, double y, double z, ref TV visitor) where TV : struct, IHitVisitor
        {
            if (s.Root == Null) return;
            Span<int> stack = stackalloc int[StackSize];
            int sp = 0;
            stack[sp++] = s.Root;
            while (sp > 0)
            {
                int id = stack[--sp];
                ref readonly var n = ref nodes[id];
                if (!n.Box.ContainsPoint(x, y, z)) continue;
                if (n.Child1 == Null)
                {
                    if (spheres[id].ContainsPoint(x, y, z) && !visitor.Hit(n.Child2)) return;
                }
                else
                {
                    stack[sp++] = n.Child1;
                    stack[sp++] = n.Child2;
                }
            }
        }

        /// <summary>Closest hit along a normalised ray, front to back. Ties go to the lowest user data. Returns the user data or -1.</summary>
        public static int RayCastClosest(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<Sphere4> spheres,
                                         double ox, double oy, double oz, double dx, double dy, double dz, double maxT, out double hitT)
        {
            hitT = maxT;
            int best = -1;
            if (s.Root == Null) return best;
            double ix = 1 / dx, iy = 1 / dy, iz = 1 / dz;
            Span<int> stack = stackalloc int[StackSize];
            int sp = 0;
            if (nodes[s.Root].Box.RayEnter(ox, oy, oz, ix, iy, iz, hitT) < double.PositiveInfinity) stack[sp++] = s.Root;
            while (sp > 0)
            {
                int id = stack[--sp];
                ref readonly var n = ref nodes[id];
                if (n.Child1 == Null)
                {
                    double t = spheres[id].Ray(ox, oy, oz, dx, dy, dz);
                    if (t < hitT || (t == hitT && best >= 0 && n.Child2 < best)) { hitT = t; best = n.Child2; }
                    continue;
                }
                double t1 = nodes[n.Child1].Box.RayEnter(ox, oy, oz, ix, iy, iz, hitT);
                double t2 = nodes[n.Child2].Box.RayEnter(ox, oy, oz, ix, iy, iz, hitT);
                bool h1 = t1 < double.PositiveInfinity, h2 = t2 < double.PositiveInfinity;
                if (t1 <= t2)
                {
                    if (h2) stack[sp++] = n.Child2;
                    if (h1) stack[sp++] = n.Child1;
                }
                else
                {
                    if (h1) stack[sp++] = n.Child1;
                    if (h2) stack[sp++] = n.Child2;
                }
            }
            return best;
        }

        /// <summary>True if <paramref name="id"/> is a live proxy (an allocated leaf).</summary>
        public static bool IsProxy(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, int id) =>
            (uint)id < (uint)s.Capacity && nodes[id].Height == 0 && nodes[id].Child1 == Null;

        /// <summary>Structural check for tests: parent links, heights, containment. Returns the number of leaves or -1.</summary>
        public static int Validate(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes)
        {
            if (s.Root == Null) return 0;
            if (nodes[s.Root].Parent != Null) return -1;
            Span<int> stack = stackalloc int[StackSize];
            int sp = 0, leaves = 0;
            stack[sp++] = s.Root;
            while (sp > 0)
            {
                int i = stack[--sp];
                ref readonly var n = ref nodes[i];
                if (n.Child1 == Null) { if (n.Height != 0) return -1; leaves++; continue; }
                ref readonly var a = ref nodes[n.Child1];
                ref readonly var b = ref nodes[n.Child2];
                if (a.Parent != i || b.Parent != i) return -1;
                if (!n.Box.Contains(a.Box) || !n.Box.Contains(b.Box)) return -1;
                if (n.Height != 1 + System.Math.Max(a.Height, b.Height)) return -1;
                stack[sp++] = n.Child1;
                stack[sp++] = n.Child2;
            }
            return leaves == s.ProxyCount ? leaves : -1;
        }
    }
}
