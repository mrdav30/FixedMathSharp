//=======================================================================
// WideConvexPrismRelations.CircularStrictOverlap.cs
//=======================================================================
// MIT License, Copyright (c) 2024-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license and copyright details.
//=======================================================================

using System;

namespace FixedMathSharp.Geometry;

/// <content>Tests open convex solids against the visible boundary of a native-yaw prism.</content>
internal static partial class WideConvexPrismRelations
{
    /// <summary>Tests strict overlap with a finite +Y cylinder or cone whose base is at -height/2.</summary>
    /// <remarks>The solid has positive dimensions and normalized rotation. The prism has an
    /// ordered convex footprint of positive area and positive half-thickness.</remarks>
    internal static bool DoesCenteredCircularSolidPenetrateConvexPrism(Vector3d center,
        FixedQuaternion rotation, Fixed64 height, Fixed64 radius, bool cone,
        Vector3d origin, Fixed64 yaw, ReadOnlySpan<Vector2d> offsets, Fixed64 halfThickness)
    {
        if (PrismContainsPoint(center, origin, yaw, offsets, halfThickness, out _))
            return true;

        var frame = new NativePrismYawFrame3d(origin, yaw);
        var solid = new CircularPrismProbe(frame, center, rotation, height, radius, cone);
        return PenetratesVisiblePrismBoundary(frame, center, origin, offsets, halfThickness, ref solid);
    }

    private interface IPrismBoundaryProbe
    {
        bool Penetrates(in NativePrismYawFrame3d frame, in FixedTriangle triangle);
    }

    private readonly struct CircularPrismProbe : IPrismBoundaryProbe
    {
        private readonly Vector3d _center;
        private readonly FixedQuaternion _rotation;
        private readonly Signed192 _height, _radius;
        private readonly bool _cone;
        private readonly CylinderPolytopeFrame _chart;

        internal CircularPrismProbe(in NativePrismYawFrame3d frame, Vector3d center,
            FixedQuaternion rotation, Fixed64 height, Fixed64 radius, bool cone)
        {
            _center = center;
            _rotation = rotation;
            _height = Signed192.Raw(height);
            _radius = Signed192.Raw(radius);
            _cone = cone;
            // All transformed points retain Q² times the exact quaternion norm
            // denominator (<2^129), within the rigid triangle kernels' domain.
            Signed192 denominator = new WideRationalBasis3d(rotation).Denominator;
            _chart = new CylinderPolytopeFrame(height, radius,
                Signed320.NarrowValue(WideArithmetic.MultiplySigned320(frame.Denominator, denominator)));
        }

        public bool Penetrates(in NativePrismYawFrame3d frame, in FixedTriangle triangle)
        {
            WideAxis3 a = CylinderPolytopeFrame.Transform(frame.GetPoint(triangle.A), _center, _rotation);
            WideAxis3 b = CylinderPolytopeFrame.Transform(frame.GetPoint(triangle.B), _center, _rotation);
            WideAxis3 c = CylinderPolytopeFrame.Transform(frame.GetPoint(triangle.C), _center, _rotation);
            if (!_cone)
                return WideOrientedBox.DoesCylinderTrianglePenetrate(_chart, a, b, c);

            // Native yaw is not necessarily unit length. Its cofactor normal
            // retains the radial metric before rotation into the cone frame.
            WideDirection3d normal = frame.GetFaceNormal(triangle).Transform(new WideRationalBasis3d(_rotation.Conjugate()));
            var geometry = new TriangleCircularGeometry(_rotation, _chart, a, b, c, normal);
            return WideFiniteAxisIntersection.DoesConeTrianglePenetrate(geometry, _height, _radius);
        }
    }

    // The center is interior to the open convex solid and outside the closed
    // prism. A segment to any shared interior point enters through a face
    // whose outward half-space strictly contains the center. Conversely, any
    // prism boundary point inside the open solid admits nearby interior points.
    private static bool PenetratesVisiblePrismBoundary<TProbe>(in NativePrismYawFrame3d frame,
        Vector3d center, Vector3d origin, ReadOnlySpan<Vector2d> offsets, Fixed64 halfThickness, ref TProbe solid)
        where TProbe : struct, IPrismBoundaryProbe
    {
        Signed192 height = WideArithmetic.Difference(center.Y, origin.Y);
        if (WideArithmetic.SubtractSigned192(WideArithmetic.Absolute(height), Signed192.Raw(halfThickness)).Sign > 0)
        {
            Fixed64 capHeight = height.Sign < 0 ? -halfThickness : halfThickness;
            Vector3d cap = offsets[0].ToVector3d(capHeight);
            for (int i = 1; i < offsets.Length - 1; i++)
            {
                var triangle = new FixedTriangle(cap, offsets[i].ToVector3d(capHeight), offsets[i + 1].ToVector3d(capHeight));
                if (solid.Penetrates(frame, triangle))
                    return true;
            }
        }

        int winding = WideConvex2dRelations.GetPlanarSweepWinding(offsets);
        RationalPoint3d point = RationalPoint3d.FromScalarPoint(center);
        Vector3d previousBottom = offsets[^1].ToVector3d(-halfThickness);
        Vector3d previousTop = offsets[^1].ToVector3d(halfThickness);
        foreach (Vector2d offset in offsets)
        {
            Vector3d bottom = offset.ToVector3d(-halfThickness);
            Vector3d top = offset.ToVector3d(halfThickness);
            WideDirection3d edge = frame.GetEdgeDirection(previousBottom, bottom);
            // The left normal in X/Z points inward for counterclockwise winding.
            var inward = new WideDirection3d(WideArithmetic.Negate(edge.Z), default, edge.X);
            WideDirection3d delta = WideTriangleRelations.GetScaledPointDifference(
                point, frame.GetPoint(previousBottom), frame.RotationDenominator);
            if (WideTriangleRelations.DotScaledDirections(inward, delta).Sign * winding < 0)
            {
                if (solid.Penetrates(frame, new FixedTriangle(previousBottom, bottom, top))
                    || solid.Penetrates(frame, new FixedTriangle(previousBottom, top, previousTop)))
                    return true;
            }
            previousBottom = bottom;
            previousTop = top;
        }
        return false;
    }
}
