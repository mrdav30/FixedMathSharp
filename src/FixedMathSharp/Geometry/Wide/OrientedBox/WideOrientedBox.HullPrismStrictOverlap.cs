//=======================================================================
// WideOrientedBox.HullPrismStrictOverlap.cs
//=======================================================================
// MIT License, Copyright (c) 2024-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;

namespace FixedMathSharp.Geometry;

/// <content>Tests a finite hull or triangle against the open interior of a convex prism.</content>
internal static partial class WideOrientedBox
{
    // Same frame and extent contract as scaled hull SAT. A prism needs just
    // one vertical direction plus its planar perimeter. Stream these directly
    // so neither triangulation nor a second copy of the footprint is needed.
    internal static bool DoesConvexHullPenetratePrism<TFrame>(
        in TFrame hull, ReadOnlySpan<Vector3d> points, ReadOnlySpan<int> triangles,
        ReadOnlySpan<int> edges, in NativePrismYawFrame3d prism,
        ReadOnlySpan<Vector2d> offsets, Fixed64 halfThickness)
        where TFrame : struct, IForwardHullFrame3d
    {
        WideDirection3d up = new(default, Signed320.One, default);
        if (!OverlapsPrismAxis(up, hull, points, prism, offsets, halfThickness))
            return false;

        for (int i = 0; i < triangles.Length; i += 3)
        {
            var face = new FixedTriangle(points[triangles[i]], points[triangles[i + 1]], points[triangles[i + 2]]);
            if (!OverlapsPrismAxis(hull.GetFaceNormal(face), hull, points, prism, offsets, halfThickness))
                return false;
        }

        for (int i = 0; i < offsets.Length; i++)
        {
            WideDirection3d wall = WideDirection3d.Cross(RimEdge(prism, offsets, i), up);
            if (!OverlapsPrismAxis(wall, hull, points, prism, offsets, halfThickness))
                return false;
        }

        for (int j = 0; j < edges.Length; j += 2)
        {
            WideDirection3d edge = hull.GetEdgeDirection(points[edges[j]], points[edges[j + 1]]);
            WideDirection3d across = WideDirection3d.Cross(edge, up);
            if (!OverlapsPrismAxis(across, hull, points, prism, offsets, halfThickness))
                return false;
            // A horizontal edge crossed with a rim edge yields up or zero.
            // A vertical one yields the wall normal. Both are already tested.
            if (edge.Y.IsZero || across.IsZero) continue;
            for (int i = 0; i < offsets.Length; i++)
            {
                WideDirection3d axis = WideDirection3d.Cross(edge, RimEdge(prism, offsets, i));
                if (!OverlapsPrismAxis(axis, hull, points, prism, offsets, halfThickness))
                    return false;
            }
        }
        return true;

        static WideDirection3d RimEdge(in NativePrismYawFrame3d frame, ReadOnlySpan<Vector2d> ring, int index)
        {
            Vector2d a = ring[index], b = ring[(index + 1) % ring.Length];
            return frame.GetEdgeDirection(new(a.X, Fixed64.Zero, a.Y), new(b.X, Fixed64.Zero, b.Y));
        }
    }

    private static bool OverlapsPrismAxis<TFrame>(
        in WideDirection3d axis, in TFrame hull, ReadOnlySpan<Vector3d> points,
        in NativePrismYawFrame3d prism, ReadOnlySpan<Vector2d> offsets, Fixed64 halfThickness)
        where TFrame : struct, IForwardHullFrame3d
    {
        if (axis.IsZero) return true;
        GetScaledHullProjection(hull, points, axis, prism.RotationDenominator, out Signed832 min, out Signed832 max);

        // Projecting the midpoint footprint against a symmetrically expanded
        // hull interval is equivalent to projecting both rims. Each signed exit
        // needs a strict witness, possibly at different polygon vertices.
        Fixed64 y = axis.Y.Sign < 0 ? -halfThickness : halfThickness;
        Signed832 reach = ProjectScaledHullPoint(RationalPoint3d.FromScalarPoint(new(Fixed64.Zero, y, Fixed64.Zero)),
            axis, hull.RotationDenominator);
        min = WideArithmetic.SubtractSigned832(min, reach);
        max = WideArithmetic.AddSigned832(max, reach);
        bool above = false, below = false;
        foreach (Vector2d offset in offsets)
        {
            Signed832 projected = ProjectScaledHullPoint(prism.GetPoint(new(offset.X, Fixed64.Zero, offset.Y)),
                axis, hull.RotationDenominator);
            above |= WideArithmetic.SubtractSigned832(projected, min).Sign > 0;
            below |= WideArithmetic.SubtractSigned832(max, projected).Sign > 0;
            if (above && below) return true;
        }
        return false;
    }
}
