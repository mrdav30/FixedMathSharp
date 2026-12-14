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

        var capsule = new CapsulePrismProbe(center, radius, first, last);
        return PenetratesVisiblePrismBoundary(frame, center, origin, offsets, halfThickness, ref capsule);
    }

    private readonly struct CapsulePrismProbe : IPrismBoundaryProbe
    {
        private readonly Vector3d _center;
        private readonly Fixed64 _radius;
        private readonly RationalPoint3d _first, _last;

        internal CapsulePrismProbe(Vector3d center, Fixed64 radius, in RationalPoint3d first, in RationalPoint3d last)
        {
            _center = center;
            _radius = radius;
            _first = first;
            _last = last;
        }

        public bool Penetrates(in NativePrismYawFrame3d frame, in FixedTriangle triangle) =>
            WideFiniteAxisIntersection.DoesRationalSegmentPenetrateTriangle(
                triangle, frame, _first, _last, _center, _radius);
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
