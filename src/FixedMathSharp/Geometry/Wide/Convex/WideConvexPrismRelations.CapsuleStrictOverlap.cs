//=======================================================================
// WideConvexPrismRelations.CapsuleStrictOverlap.cs
//=======================================================================
// MIT License, Copyright (c) 2024-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license and copyright details.
//=======================================================================

using System;

namespace FixedMathSharp.Geometry;

/// <content>Classifies strict capsule overlap with convex prisms before rounding.</content>
internal static partial class WideConvexPrismRelations
{
    /// <summary>Tests whether the distance from a finite capsule core to the prism is less than its radius.</summary>
    /// <remarks>
    /// The footprint is an ordered convex polygon of positive area. The local
    /// axis and rotation are normalized, and dimensions are nonnegative.
    /// </remarks>
    internal static bool DoesCenteredCapsulePenetrateConvexPrism(Vector3d center, FixedQuaternion rotation,
        Vector3d localAxis, Fixed64 axisLength, Fixed64 radius, Vector3d origin, Fixed64 yaw,
        ReadOnlySpan<Vector2d> offsets, Fixed64 halfThickness)
    {
        if (axisLength == Fixed64.Zero)
            return DoesSpherePenetrateConvexPrism(center, radius, origin, yaw, offsets, halfThickness);
        if (radius <= Fixed64.Zero)
            return false;
        if (localAxis == Vector3d.Up && rotation.X == Fixed64.Zero && rotation.Z == Fixed64.Zero)
            return DoesUprightCapsulePenetrateConvexPrism(center, axisLength, radius, origin, yaw, offsets, halfThickness);
        if (PrismContainsPoint(center, origin, yaw, offsets, halfThickness, out _))
            return true;

        var frame = new NativePrismYawFrame3d(origin, yaw);
        RationalPoint3d first = RationalPoint3d.FromAnchor(WideGeometry.GetCenteredCapsuleSupportAnchor(
            center, rotation, localAxis, axisLength, Fixed64.Zero, Vector3d.Zero, -1));
        RationalPoint3d last = RationalPoint3d.FromAnchor(WideGeometry.GetCenteredCapsuleSupportAnchor(
            center, rotation, localAxis, axisLength, Fixed64.Zero, Vector3d.Zero, 1));

        // An exterior core that crosses the prism hits a boundary from its
        // exterior half-space. At an exterior closest point the displacement
        // is in the incident outward normal cone, so at least one incident
        // plane also sees the core. Each plane is affine along the segment,
        // so we only need faces with an endpoint on or outside their plane.
        if (DoesCapsuleCorePenetratePrismCap(frame, first, last, center, radius, offsets, -halfThickness, Vector3d.Down)
            || DoesCapsuleCorePenetratePrismCap(frame, first, last, center, radius, offsets, halfThickness, Vector3d.Up))
            return true;

        int winding = WideConvex2dRelations.GetPlanarSweepWinding(offsets);
        Vector3d previousBottom = offsets[^1].ToVector3d(-halfThickness);
        Vector3d previousTop = offsets[^1].ToVector3d(halfThickness);
        foreach (Vector2d offset in offsets)
        {
            Vector3d bottom = offset.ToVector3d(-halfThickness);
            Vector3d top = offset.ToVector3d(halfThickness);
            if (IsPrismWallVisibleToCapsuleCore(frame, first, last, previousBottom, bottom, winding))
            {
                var lower = new FixedTriangle(previousBottom, bottom, top);
                var upper = new FixedTriangle(previousBottom, top, previousTop);
                if (WideFiniteAxisIntersection.DoesRationalSegmentPenetrateTriangle(
                        lower, frame, first, last, center, radius)
                    || WideFiniteAxisIntersection.DoesRationalSegmentPenetrateTriangle(
                        upper, frame, first, last, center, radius))
                    return true;
            }
            previousBottom = bottom;
            previousTop = top;
        }
        return false;
    }

    private static bool DoesCapsuleCorePenetratePrismCap(in NativePrismYawFrame3d frame,
        in RationalPoint3d first, in RationalPoint3d last, Vector3d center, Fixed64 radius,
        ReadOnlySpan<Vector2d> offsets, Fixed64 capHeight, Vector3d outward)
    {
        Vector3d cap = offsets[0].ToVector3d(capHeight);
        RationalPoint3d pointOnCap = frame.GetPoint(cap);
        if (RationalPoint3d.CompareProjection(first, pointOnCap, outward) < 0
            && RationalPoint3d.CompareProjection(last, pointOnCap, outward) < 0)
            return false;

        for (int i = 1; i < offsets.Length - 1; i++)
        {
            var triangle = new FixedTriangle(cap, offsets[i].ToVector3d(capHeight),
                offsets[i + 1].ToVector3d(capHeight));
            if (WideFiniteAxisIntersection.DoesRationalSegmentPenetrateTriangle(
                    triangle, frame, first, last, center, radius))
                return true;
        }
        return false;
    }

    private static bool IsPrismWallVisibleToCapsuleCore(in NativePrismYawFrame3d frame,
        in RationalPoint3d first, in RationalPoint3d last, Vector3d start, Vector3d end, int winding)
    {
        WideDirection3d edge = frame.GetEdgeDirection(start, end);
        // The left normal in X/Z points inward for counterclockwise winding.
        // Native yaw preserves winding, including its nonunit scalar metric.
        var inward = new WideDirection3d(WideArithmetic.Negate(edge.Z), default, edge.X);
        RationalPoint3d pointOnWall = frame.GetPoint(start);
        WideDirection3d firstDelta = WideTriangleRelations.GetScaledPointDifference(first, pointOnWall, frame.RotationDenominator);
        if (WideTriangleRelations.DotScaledDirections(inward, firstDelta).Sign * winding <= 0)
            return true;
        WideDirection3d lastDelta = WideTriangleRelations.GetScaledPointDifference(last, pointOnWall, frame.RotationDenominator);
        return WideTriangleRelations.DotScaledDirections(inward, lastDelta).Sign * winding <= 0;
    }

    private static bool DoesUprightCapsulePenetrateConvexPrism(Vector3d center,
        Fixed64 axisLength, Fixed64 radius, Vector3d origin, Fixed64 yaw,
        ReadOnlySpan<Vector2d> offsets, Fixed64 halfThickness)
    {
        // Pure yaw leaves the core vertical. Its distance to the prism is
        // the sum in quadrature of footprint and interval distances. Double
        // before subtracting the core length to retain half-raw endpoints.
        Signed192 centerGap = WideArithmetic.Absolute(WideArithmetic.Difference(center.Y, origin.Y));
        Signed192 slabGap = WideArithmetic.SubtractSigned192(centerGap, Signed192.Raw(halfThickness));
        Signed192 twiceGap = WideArithmetic.SubtractSigned192(
            WideArithmetic.AddSigned192(slabGap, slabGap), Signed192.Raw(axisLength));
        Signed192 rawRadius = Signed192.Raw(radius);
        Signed192 twiceRadius = WideArithmetic.AddSigned192(rawRadius, rawRadius);
        Signed320 remainingSquared = WideArithmetic.MultiplySigned192(twiceRadius, twiceRadius);
        if (twiceGap.Sign > 0)
            remainingSquared = WideArithmetic.SubtractSigned320(
                remainingSquared, WideArithmetic.MultiplySigned192(twiceGap, twiceGap));

        return remainingSquared.Sign > 0 && WideConvex2dRelations.IsPointWithinSquaredDistanceOfConvex(
            new Vector2d(center.X, center.Z), new Vector2d(origin.X, origin.Z), yaw, offsets,
            remainingSquared, Fixed64.Quarter);
    }
}
