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
        /// <summary>Index of the root node, or <see cref="DynamicTree.Null"/> if the tree is empty.</summary>
        public int Root;
        /// <summary>First node of the free list, or <see cref="DynamicTree.Null"/> if no node is free.</summary>
        public int Free;
        /// <summary>Nodes in use: the proxies and the interior nodes above them.</summary>
        public int NodeCount;
        /// <summary>Number of live proxies.</summary>
        public int ProxyCount;
        /// <summary>
        /// Nodes managed by the tree, used and free; set by <see cref="DynamicTree.Initialize"/> and
        /// <see cref="DynamicTree.Grow"/>.
        /// </summary>
        public int Capacity;
        /// <summary>Fat-box margin; each primitive's <see cref="IPrimitiveOps{T}.FatBounds"/> defines how it applies (spheres: radius R + MarginAbsolute + MarginRelative * R).</summary>
        public double MarginAbsolute;
        /// <summary>Fat-box margin relative to the primitive's size; see <see cref="MarginAbsolute"/>.</summary>
        public double MarginRelative;
    }

    /// <summary>
    /// Incremental AABB tree (b2DynamicTree design): fat leaves, SAH insertion with inheritance cost and AVL
    /// rotations. Static and allocation-free over caller-owned spans; the caller grows storage when
    /// <see cref="NeedsCapacity"/> says so and then calls <see cref="Grow"/>.
    /// Proxy ids are node indices. Destroying a proxy frees its id, which CreateProxy may then give to a new proxy.
    /// DestroyProxy and MoveProxy ignore ids that are not live proxies (<see cref="IsProxy"/>); GetUserData does not check.
    /// If <c>nodes</c> is shorter than <see cref="DynamicTreeState.Capacity"/>, no proxy can be created, moved or
    /// destroyed, and queries find nothing.
    /// Spheres need not be finite: one with a NaN field matches nothing, and one with an infinite radius covers everything.
    /// </summary>
    public static class DynamicTree
    {
        /// <summary>Index that refers to no node.</summary>
        public const int Null = -1;
        internal const int StackSize = 128;

        /// <summary>
        /// Resets <paramref name="s"/> to an empty tree with all of <paramref name="nodes"/> on the free list; their
        /// contents are discarded.
        /// </summary>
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
        public static bool NeedsCapacity(in DynamicTreeState s, int proxies = 1) => s.NodeCount + 2L * proxies > s.Capacity;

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

        internal static int Allocate(ref DynamicTreeState s, Span<DynamicTreeNode> nodes)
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

        /// <summary>Inserts a proxy with the given fat box and returns its id. The caller must ensure capacity (<see cref="NeedsCapacity"/>).</summary>
        internal static int AddLeaf(ref DynamicTreeState s, Span<DynamicTreeNode> nodes, in Box3 fatBox, int userData)
        {
            int id = Allocate(ref s, nodes);
            nodes[id].Box = fatBox;
            nodes[id].Child2 = userData;
            InsertLeaf(ref s, nodes, id);
            s.ProxyCount++;
            return id;
        }

        /// <summary>Gives a live proxy a new fat box and its place in the tree.</summary>
        internal static void ReinsertLeaf(ref DynamicTreeState s, Span<DynamicTreeNode> nodes, int id, in Box3 fatBox)
        {
            RemoveLeaf(ref s, nodes, id);
            nodes[id].Box = fatBox;
            InsertLeaf(ref s, nodes, id);
        }

        /// <summary>Removes a proxy. Returns false and changes nothing if <paramref name="id"/> is not a live proxy.</summary>
        public static bool DestroyProxy(ref DynamicTreeState s, Span<DynamicTreeNode> nodes, int id)
        {
            if (!IsProxy(s, nodes, id)) return false;
            RemoveLeaf(ref s, nodes, id);
            Release(ref s, nodes, id);
            s.ProxyCount--;
            return true;
        }

        /// <summary>User data of proxy <paramref name="id"/>. The caller must ensure that the proxy is live (<see cref="IsProxy"/>).</summary>
        public static int GetUserData(ReadOnlySpan<DynamicTreeNode> nodes, int id) => nodes[id].Child2;

        internal static void InsertLeaf(ref DynamicTreeState s, Span<DynamicTreeNode> nodes, int leaf)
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

        internal static void RemoveLeaf(ref DynamicTreeState s, Span<DynamicTreeNode> nodes, int leaf)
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

        /// <summary>
        /// True if <paramref name="id"/> is a live proxy (an allocated leaf). Always false if <paramref name="nodes"/> is
        /// shorter than <see cref="DynamicTreeState.Capacity"/>, because tree links could point past its end.
        /// </summary>
        public static bool IsProxy(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, int id) =>
            (uint)id < (uint)s.Capacity && nodes.Length >= s.Capacity && nodes[id].Height == 0 && nodes[id].Child1 == Null;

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

        /// <summary>Sphere overload of <see cref="DynamicTree{T, TOps}.CreateProxy"/>.</summary>
        public static int CreateProxy(ref DynamicTreeState s, Span<DynamicTreeNode> nodes, Span<Sphere4> spheres, in Sphere4 sphere, int userData)
        {
            var ops = new SphereOps();
            return DynamicTree<Sphere4, SphereOps>.CreateProxy(ref s, nodes, spheres, sphere, userData, ref ops);
        }

        /// <summary>Sphere overload of <see cref="DynamicTree{T, TOps}.MoveProxy"/>.</summary>
        public static bool MoveProxy(ref DynamicTreeState s, Span<DynamicTreeNode> nodes, Span<Sphere4> spheres, int id, in Sphere4 sphere)
        {
            var ops = new SphereOps();
            return DynamicTree<Sphere4, SphereOps>.MoveProxy(ref s, nodes, spheres, id, sphere, ref ops);
        }

        /// <summary>Sphere overload of <see cref="DynamicTree{T, TOps}.QuerySphere"/>.</summary>
        public static void QuerySphere<TV>(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<Sphere4> spheres,
                                           double x, double y, double z, double r, ref TV visitor) where TV : struct, IHitVisitor
        {
            var ops = new SphereOps();
            DynamicTree<Sphere4, SphereOps>.QuerySphere(s, nodes, spheres, x, y, z, r, ref ops, ref visitor);
        }

        /// <summary>Sphere overload of <see cref="DynamicTree{T, TOps}.QueryPoint"/>.</summary>
        public static void QueryPoint<TV>(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<Sphere4> spheres,
                                          double x, double y, double z, ref TV visitor) where TV : struct, IHitVisitor
        {
            var ops = new SphereOps();
            DynamicTree<Sphere4, SphereOps>.QueryPoint(s, nodes, spheres, x, y, z, ref ops, ref visitor);
        }

        /// <summary>Sphere overload of <see cref="DynamicTree{T, TOps}.Query"/>.</summary>
        public static void Query<TQ, TV>(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<Sphere4> spheres,
                                         ref TQ volume, ref TV visitor) where TQ : struct, IVolumeQuery<Sphere4> where TV : struct, IHitVisitor =>
            DynamicTree<Sphere4, SphereOps>.Query(s, nodes, spheres, ref volume, ref visitor);

        /// <summary>Sphere overload of <see cref="DynamicTree{T, TOps}.RayCastClosest(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps, out double)"/>.</summary>
        public static int RayCastClosest(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<Sphere4> spheres,
                                         double ox, double oy, double oz, double dx, double dy, double dz, double maxT, out double hitT)
        {
            var ops = new SphereOps();
            return DynamicTree<Sphere4, SphereOps>.RayCastClosest(s, nodes, spheres, new RayQuery(ox, oy, oz, dx, dy, dz), maxT, ref ops, out hitT);
        }

        /// <summary>Sphere overload of <see cref="DynamicTree{T, TOps}.RayCastClosest{TF}(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps, ref TF, out double)"/>.</summary>
        public static int RayCastClosest<TF>(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<Sphere4> spheres,
                                             in RayQuery ray, double maxT, ref TF filter, out double hitT) where TF : struct, IRayFilter
        {
            var ops = new SphereOps();
            return DynamicTree<Sphere4, SphereOps>.RayCastClosest(s, nodes, spheres, ray, maxT, ref ops, ref filter, out hitT);
        }

        /// <summary>Sphere overload of <see cref="DynamicTree{T, TOps}.RayCastAny(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps)"/>.</summary>
        public static bool RayCastAny(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<Sphere4> spheres,
                                      double ox, double oy, double oz, double dx, double dy, double dz, double maxT)
        {
            var ops = new SphereOps();
            return DynamicTree<Sphere4, SphereOps>.RayCastAny(s, nodes, spheres, new RayQuery(ox, oy, oz, dx, dy, dz), maxT, ref ops);
        }

        /// <summary>Sphere overload of <see cref="DynamicTree{T, TOps}.RayCastAny{TF}(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps, ref TF)"/>.</summary>
        public static bool RayCastAny<TF>(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<Sphere4> spheres,
                                          in RayQuery ray, double maxT, ref TF filter) where TF : struct, IRayFilter
        {
            var ops = new SphereOps();
            return DynamicTree<Sphere4, SphereOps>.RayCastAny(s, nodes, spheres, ray, maxT, ref ops, ref filter);
        }

        /// <summary>Sphere overload of <see cref="DynamicTree{T, TOps}.Nearest(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, double, double, double, ref TOps, out double)"/>.</summary>
        public static int Nearest(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<Sphere4> spheres,
                                  double x, double y, double z, out double distance)
        {
            var ops = new SphereOps();
            return DynamicTree<Sphere4, SphereOps>.Nearest(s, nodes, spheres, x, y, z, ref ops, out distance);
        }

        /// <summary>Sphere overload of <see cref="DynamicTree{T, TOps}.Nearest(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, double, double, double, double, ref TOps, out double)"/>.</summary>
        public static int Nearest(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<Sphere4> spheres,
                                  double x, double y, double z, double maxDistance, out double distance)
        {
            var ops = new SphereOps();
            return DynamicTree<Sphere4, SphereOps>.Nearest(s, nodes, spheres, x, y, z, maxDistance, ref ops, out distance);
        }

        /// <summary>Sphere overload of <see cref="DynamicTree{T, TOps}.NearestK(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, double, double, double, Span{BvhHit}, double, ref TOps)"/>.</summary>
        public static int NearestK(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<Sphere4> spheres,
                                   double x, double y, double z, Span<BvhHit> hits, double maxDistance = double.PositiveInfinity)
        {
            var ops = new SphereOps();
            return DynamicTree<Sphere4, SphereOps>.NearestK(s, nodes, spheres, x, y, z, hits, maxDistance, ref ops);
        }

        /// <summary>Sphere overload of <see cref="DynamicTree{T, TOps}.ForEachOverlappingPair"/>.</summary>
        public static void ForEachOverlappingPair<TP>(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<Sphere4> spheres,
                                                      ref TP pairs) where TP : struct, IPairVisitor
        {
            var ops = new SphereOps();
            DynamicTree<Sphere4, SphereOps>.ForEachOverlappingPair(s, nodes, spheres, ref ops, ref pairs);
        }
    }

    /// <summary>
    /// The <see cref="DynamicTree"/> operations that touch primitives of type <typeparamref name="T"/>, whose geometry
    /// <typeparamref name="TOps"/> provides. Initialize, Grow, DestroyProxy, GetUserData, IsProxy and Validate do not
    /// depend on the primitive type and stay on <see cref="DynamicTree"/>. A NaN in
    /// <see cref="IPrimitiveOps{T}.FatBounds"/> gives a NaN box that hides other proxies from queries.
    /// </summary>
    public static class DynamicTree<T, TOps> where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        private const int Null = DynamicTree.Null;
        private const int StackSize = DynamicTree.StackSize;

        /// <summary>
        /// Inserts a proxy and returns its id. Returns Null if the tree needs more capacity, or if <paramref name="nodes"/>
        /// or <paramref name="prims"/> is shorter than <see cref="DynamicTreeState.Capacity"/>.
        /// </summary>
        public static int CreateProxy(ref DynamicTreeState s, Span<DynamicTreeNode> nodes, Span<T> prims, in T prim, int userData, ref TOps ops)
        {
            if (DynamicTree.NeedsCapacity(s) || nodes.Length < s.Capacity || prims.Length < s.Capacity) return Null;
            int id = DynamicTree.AddLeaf(ref s, nodes, ops.FatBounds(prim, s.MarginAbsolute, s.MarginRelative), userData);
            prims[id] = prim;
            return id;
        }

        /// <summary>
        /// Updates the exact primitive; reinserts only if it left its fat box. Returns true if it reinserted. Returns false
        /// and changes nothing if <paramref name="id"/> is not a live proxy or is past the end of <paramref name="prims"/>.
        /// </summary>
        public static bool MoveProxy(ref DynamicTreeState s, Span<DynamicTreeNode> nodes, Span<T> prims, int id, in T prim, ref TOps ops)
        {
            if (!DynamicTree.IsProxy(s, nodes, id) || id >= prims.Length) return false;
            prims[id] = prim;
            if (nodes[id].Box.Contains(ops.Bounds(prim))) return false;
            DynamicTree.ReinsertLeaf(ref s, nodes, id, ops.FatBounds(prim, s.MarginAbsolute, s.MarginRelative));
            return true;
        }

        /// <summary>
        /// Visits the user data of every proxy that overlaps the query sphere (strict). Boxes are tested against r
        /// widened by <see cref="FlatBvh.Slack"/>; primitives are tested exactly.
        /// </summary>
        public static void QuerySphere<TV>(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<T> prims,
                                           double x, double y, double z, double r, ref TOps ops, ref TV visitor) where TV : struct, IHitVisitor
        {
            if (s.Root == Null || nodes.Length < s.Capacity || prims.Length < s.Capacity) return;
            double rBox = r * FlatBvh.Slack;
            Span<int> stack = stackalloc int[StackSize];
            int sp = 0;
            stack[sp++] = s.Root;
            while (sp > 0)
            {
                int id = stack[--sp];
                ref readonly var n = ref nodes[id];
                if (!n.Box.OverlapsSphere(x, y, z, rBox)) continue;
                if (n.Child1 == Null)
                {
                    if (ops.OverlapsSphere(prims[id], x, y, z, r) && !visitor.Hit(n.Child2)) return;
                }
                else
                {
                    stack[sp++] = n.Child1;
                    stack[sp++] = n.Child2;
                }
            }
        }

        /// <summary>Visits the user data of every proxy that strictly contains the point.</summary>
        public static void QueryPoint<TV>(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<T> prims,
                                          double x, double y, double z, ref TOps ops, ref TV visitor) where TV : struct, IHitVisitor
        {
            if (s.Root == Null || nodes.Length < s.Capacity || prims.Length < s.Capacity) return;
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
                    if (ops.ContainsPoint(prims[id], x, y, z) && !visitor.Hit(n.Child2)) return;
                }
                else
                {
                    stack[sp++] = n.Child1;
                    stack[sp++] = n.Child2;
                }
            }
        }

        /// <summary>
        /// Visits the user data of every proxy that overlaps <paramref name="volume"/>, which the caller defines.
        /// Enters a node if <see cref="IVolumeQuery{T}.MayOverlap"/> is true for its box and reports a proxy if
        /// <see cref="IVolumeQuery{T}.Overlaps"/> is true. Unlike <see cref="QuerySphere"/>, no test is widened:
        /// the volume must follow the rules of <see cref="IVolumeQuery{T}"/>. Hits arrive in no particular order.
        /// </summary>
        public static void Query<TQ, TV>(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<T> prims,
                                         ref TQ volume, ref TV visitor) where TQ : struct, IVolumeQuery<T> where TV : struct, IHitVisitor
        {
            if (s.Root == Null || nodes.Length < s.Capacity || prims.Length < s.Capacity) return;
            Span<int> stack = stackalloc int[StackSize];
            int sp = 0;
            stack[sp++] = s.Root;
            while (sp > 0)
            {
                int id = stack[--sp];
                ref readonly var n = ref nodes[id];
                if (!volume.MayOverlap(n.Box)) continue;
                if (n.Child1 == Null)
                {
                    if (volume.Overlaps(prims[id]) && !visitor.Hit(n.Child2)) return;
                }
                else
                {
                    stack[sp++] = n.Child1;
                    stack[sp++] = n.Child2;
                }
            }
        }

        /// <summary>
        /// Closest hit along a normalized ray with t &lt;= maxT, front to back. Ties go to the lowest user data. Returns the
        /// user data or -1, so a proxy whose user data is -1 cannot be told from a miss: keep user data non-negative.
        /// <paramref name="hitT"/> is the hit distance, or maxT on a miss.
        /// Boxes are tested against hitT widened by <see cref="FlatBvh.Slack"/>; primitives are compared exactly.
        /// </summary>
        public static int RayCastClosest(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<T> prims,
                                         in RayQuery ray, double maxT, ref TOps ops, out double hitT)
        {
            var all = new AcceptEveryHit();
            return RayCastClosest(s, nodes, prims, ray, maxT, ref ops, ref all, out hitT);
        }

        /// <summary>
        /// Closest hit that <paramref name="filter"/> accepts, with the rules of the unfiltered overload. The filter is only asked
        /// about hits that would become the closest so far, in traversal order. A filter that rejects every hit therefore
        /// sees all of them with t &lt;= maxT, each once.
        /// </summary>
        public static int RayCastClosest<TF>(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<T> prims,
                                             in RayQuery ray, double maxT, ref TOps ops, ref TF filter, out double hitT) where TF : struct, IRayFilter
        {
            hitT = maxT;
            int best = -1;
            bool found = false;
            if (s.Root == Null || nodes.Length < s.Capacity || prims.Length < s.Capacity) return best;
            double ox = ray.OX, oy = ray.OY, oz = ray.OZ, ix = ray.IX, iy = ray.IY, iz = ray.IZ;
            Span<int> stack = stackalloc int[StackSize];
            int sp = 0;
            if (nodes[s.Root].Box.RayEnter(ox, oy, oz, ix, iy, iz, hitT * FlatBvh.Slack) < double.PositiveInfinity) stack[sp++] = s.Root;
            while (sp > 0)
            {
                int id = stack[--sp];
                ref readonly var n = ref nodes[id];
                if (n.Child1 == Null)
                {
                    double t = ops.Ray(prims[id], ray);
                    // closed at maxT: a hit exactly at hitT counts while nothing is found yet; a miss is +inf and never counts
                    if ((t < hitT || (t == hitT && t < double.PositiveInfinity && (!found || n.Child2 < best)))
                        && filter.Accept(n.Child2, t)) { hitT = t; best = n.Child2; found = true; }
                    continue;
                }
                double tMax = hitT * FlatBvh.Slack;
                double t1 = nodes[n.Child1].Box.RayEnter(ox, oy, oz, ix, iy, iz, tMax);
                double t2 = nodes[n.Child2].Box.RayEnter(ox, oy, oz, ix, iy, iz, tMax);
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

        /// <summary>
        /// True if a normalized ray hits any primitive with t &lt;= maxT, for example to test line of sight. The same answer as
        /// whether RayCastClosest finds a hit, but it stops at the first one it meets. That one depends on the tree's
        /// shape, so it is not reported.
        /// </summary>
        public static bool RayCastAny(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<T> prims,
                                      in RayQuery ray, double maxT, ref TOps ops)
        {
            var all = new AcceptEveryHit();
            return RayCastAny(s, nodes, prims, ray, maxT, ref ops, ref all);
        }

        /// <summary>
        /// True if a normalized ray hits any primitive with t &lt;= maxT that <paramref name="filter"/> accepts. Stops at the first
        /// accepted hit, so the filter may not see the others.
        /// </summary>
        public static bool RayCastAny<TF>(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<T> prims,
                                          in RayQuery ray, double maxT, ref TOps ops, ref TF filter) where TF : struct, IRayFilter
        {
            if (s.Root == Null || nodes.Length < s.Capacity || prims.Length < s.Capacity) return false;
            double ox = ray.OX, oy = ray.OY, oz = ray.OZ, ix = ray.IX, iy = ray.IY, iz = ray.IZ, tMax = maxT * FlatBvh.Slack;
            Span<int> stack = stackalloc int[StackSize];
            int sp = 0;
            stack[sp++] = s.Root;
            while (sp > 0)
            {
                int id = stack[--sp];
                ref readonly var n = ref nodes[id];
                if (!(n.Box.RayEnter(ox, oy, oz, ix, iy, iz, tMax) < double.PositiveInfinity)) continue;
                if (n.Child1 == Null)
                {
                    double t = ops.Ray(prims[id], ray);
                    if (t <= maxT && t < double.PositiveInfinity && filter.Accept(n.Child2, t)) return true;
                }
                else
                {
                    stack[sp++] = n.Child1;
                    stack[sp++] = n.Child2;
                }
            }
            return false;
        }

        /// <summary>
        /// Proxy with the smallest signed <see cref="IPrimitiveOps{T}.Distance"/> to the point (negative inside). Returns
        /// its user data or -1, so keep user data non-negative, as for RayCastClosest. Ties go to the lowest user data.
        /// <paramref name="distance"/> is +inf if there is none. Boxes are pruned with the distance widened as
        /// <see cref="FlatBvh.Slack"/> describes; primitives are compared exactly.
        /// </summary>
        public static int Nearest(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<T> prims,
                                  double x, double y, double z, ref TOps ops, out double distance) =>
            Nearest(s, nodes, prims, x, y, z, double.PositiveInfinity, ref ops, out distance);

        /// <summary>
        /// Nearest proxy among those whose signed <see cref="IPrimitiveOps{T}.Distance"/> to the point is at most
        /// <paramref name="maxDistance"/>; a distance of exactly maxDistance counts. Returns its user data or -1, with
        /// the rules of the overload without a limit. A NaN limit finds nothing.
        /// </summary>
        public static int Nearest(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<T> prims,
                                  double x, double y, double z, double maxDistance, ref TOps ops, out double distance)
        {
            distance = double.PositiveInfinity;
            int best = -1;
            bool found = false;
            if (s.Root == Null || nodes.Length < s.Capacity || prims.Length < s.Capacity) return best;
            Span<int> stack = stackalloc int[StackSize];
            int sp = 0;
            stack[sp++] = s.Root;
            // closed at maxDistance: a distance equal to the bound counts while nothing is found yet
            double bound = maxDistance;
            bool finite = FlatBvh.IsFinite(nodes[s.Root].Box);
            double pad = FlatBvh.Pad(nodes[s.Root].Box, x, y, z);
            double boundSq = FlatBvh.BoundSq(bound, pad);
            while (sp > 0)
            {
                int id = stack[--sp];
                ref readonly var n = ref nodes[id];
                if (n.Box.DistanceSq(x, y, z) > (finite ? boundSq : FlatBvh.BoundSq(bound, FlatBvh.Pad(n.Box, x, y, z)))) continue;
                if (n.Child1 == Null)
                {
                    double d = ops.Distance(prims[id], x, y, z);
                    if (d < bound || (d == bound && d < double.PositiveInfinity && (!found || n.Child2 < best)))
                    {
                        bound = d;
                        best = n.Child2;
                        found = true;
                        boundSq = FlatBvh.BoundSq(d, pad);
                    }
                    continue;
                }
                double d1 = nodes[n.Child1].Box.DistanceSq(x, y, z), d2 = nodes[n.Child2].Box.DistanceSq(x, y, z);
                if (d1 <= d2) { stack[sp++] = n.Child2; stack[sp++] = n.Child1; }
                else { stack[sp++] = n.Child1; stack[sp++] = n.Child2; }
            }
            if (found) distance = bound;
            return best;
        }

        /// <summary>
        /// <see cref="NearestK(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, double, double, double, Span{BvhHit}, double, ref TOps)"/>
        /// without a distance limit.
        /// </summary>
        public static int NearestK(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<T> prims,
                                   double x, double y, double z, Span<BvhHit> hits, ref TOps ops) =>
            NearestK(s, nodes, prims, x, y, z, hits, double.PositiveInfinity, ref ops);

        /// <summary>
        /// The proxies nearest to the point by signed <see cref="IPrimitiveOps{T}.Distance"/> (negative inside), at most
        /// <c>hits.Length</c> of them and none farther than <paramref name="maxDistance"/>; a distance of exactly
        /// maxDistance counts. Writes them to the start of <paramref name="hits"/>, nearest first, with user data and
        /// distance, and returns how many it wrote; the rest of the span is left as it was. Equally far proxies are
        /// taken and ordered by user data, lowest first, so the result does not depend on the shape of the tree if user
        /// data is unique. A proxy with a NaN or +inf distance is never reported, and a NaN limit finds nothing.
        /// <para>
        /// The span is the only working storage. A query costs O(log k) per proxy it accepts. Boxes are pruned with the
        /// distance widened as <see cref="FlatBvh.Slack"/> describes.
        /// </para>
        /// </summary>
        public static int NearestK(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<T> prims,
                                   double x, double y, double z, Span<BvhHit> hits, double maxDistance, ref TOps ops)
        {
            int capacity = hits.Length, count = 0;
            if (s.Root == Null || nodes.Length < s.Capacity || prims.Length < s.Capacity || capacity == 0) return 0;
            Span<int> stack = stackalloc int[StackSize];
            int sp = 0;
            stack[sp++] = s.Root;
            // the limit until the heap is full, then the distance of its worst hit
            double bound = maxDistance;
            bool finite = FlatBvh.IsFinite(nodes[s.Root].Box);
            double pad = FlatBvh.Pad(nodes[s.Root].Box, x, y, z);
            double boundSq = FlatBvh.BoundSq(bound, pad);
            while (sp > 0)
            {
                int id = stack[--sp];
                ref readonly var n = ref nodes[id];
                if (n.Box.DistanceSq(x, y, z) > (finite ? boundSq : FlatBvh.BoundSq(bound, FlatBvh.Pad(n.Box, x, y, z)))) continue;
                if (n.Child1 == Null)
                {
                    double d = ops.Distance(prims[id], x, y, z);
                    if (!(d <= bound) || d == double.PositiveInfinity) continue; // too far, NaN or no distance
                    var hit = new BvhHit { Index = n.Child2, Distance = d };
                    if (count < capacity)
                    {
                        HitHeap.Push(hits, count++, hit);
                        if (count < capacity) continue;
                    }
                    else
                    {
                        if (d == bound && hit.Index >= hits[0].Index) continue;
                        HitHeap.ReplaceWorst(hits, count, hit);
                    }
                    bound = hits[0].Distance;
                    boundSq = FlatBvh.BoundSq(bound, pad);
                    continue;
                }
                double d1 = nodes[n.Child1].Box.DistanceSq(x, y, z), d2 = nodes[n.Child2].Box.DistanceSq(x, y, z);
                if (d1 <= d2) { stack[sp++] = n.Child2; stack[sp++] = n.Child1; }
                else { stack[sp++] = n.Child1; stack[sp++] = n.Child2; }
            }
            HitHeap.Sort(hits, count);
            return count;
        }

        /// <summary>
        /// Every pair of proxies whose primitives overlap, each reported once with the user data of both (broad phase).
        /// The exact primitives are tested, not the fat boxes, so the pairs are those a <see cref="FlatBvh{T, TOps}"/>
        /// over the same primitives reports. Pairs arrive in no particular order. The visitor must not edit the tree.
        /// </summary>
        public static void ForEachOverlappingPair<TP>(in DynamicTreeState s, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<T> prims,
                                                      ref TOps ops, ref TP pairs) where TP : struct, IPairVisitor
        {
            if (s.Root == Null || nodes.Length < s.Capacity || prims.Length < s.Capacity) return;
            Span<int> stack = stackalloc int[StackSize];
            for (int a = 0; a < s.Capacity; a++)
            {
                if (nodes[a].Height != 0) continue; // interior nodes are higher, free nodes are -1
                ref readonly var pa = ref prims[a];
                int userData = nodes[a].Child2;
                // Two proxies meet at one node: their lowest common ancestor. The proxy below its first child tests
                // the subtree of its second child, so each pair is tested once and no proxy meets itself.
                for (int child = a, parent = nodes[a].Parent; parent != Null; child = parent, parent = nodes[parent].Parent)
                {
                    if (nodes[parent].Child1 != child) continue;
                    int sp = 0;
                    stack[sp++] = nodes[parent].Child2;
                    while (sp > 0)
                    {
                        int id = stack[--sp];
                        ref readonly var n = ref nodes[id];
                        if (!ops.MayOverlap(pa, n.Box)) continue;
                        if (n.Child1 == Null)
                        {
                            if (ops.Overlaps(prims[id], pa)) pairs.Pair(userData, n.Child2);
                        }
                        else
                        {
                            stack[sp++] = n.Child1;
                            stack[sp++] = n.Child2;
                        }
                    }
                }
            }
        }
    }
}
