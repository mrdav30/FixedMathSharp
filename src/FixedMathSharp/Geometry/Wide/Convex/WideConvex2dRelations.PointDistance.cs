//=======================================================================
// WideConvex2dRelations.PointDistance.cs
//=======================================================================
// MIT License, Copyright (c) 2024-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license and copyright details.
//=======================================================================

using System;

namespace FixedMathSharp.Geometry;

/// <content>Classifies exact planar point distance to convex footprints.</content>
internal static partial class WideConvex2dRelations
{
    // The positive threshold is squaredRawDistance times squaredDistanceScale
    // in raw coordinate units. The scale may encode a fractional bound.
    internal static bool IsPointWithinSquaredDistanceOfConvex(Vector2d point, Vector2d origin,
        Fixed64 rotation, ReadOnlySpan<Vector2d> offsets, Signed320 squaredRawDistance, Fixed64 squaredDistanceScale)
    {
        if (ContainsPoint(point, origin, rotation, offsets))
            return true;

        // Keep the rotated vertices and projected distance at product scale.
        // Coordinate differences need fewer than 100 bits, so the squared
        // cross products and squared-threshold comparisons fit 576 bits.
        var relative = new WideAxis2d(
            WideArithmetic.ShiftLeftSigned192By32(WideArithmetic.Difference(point.X, origin.X)),
            WideArithmetic.ShiftLeftSigned192By32(WideArithmetic.Difference(point.Y, origin.Y)));
        Signed320 limit = Signed320.NarrowValue(
            WideArithmetic.MultiplySigned320(squaredRawDistance, WideArithmetic.Scale(squaredDistanceScale)));
        var frame = new RotationFrame2d(rotation);
        GetRotatedOffset(frame, offsets[^1], out Signed192 startX, out Signed192 startY);
        var start = new WideAxis2d(startX, startY);
        foreach (Vector2d offset in offsets)
        {
            GetRotatedOffset(frame, offset, out Signed192 endX, out Signed192 endY);
            var end = new WideAxis2d(endX, endY);
            if (IsPointNearSegment(relative, start, end, limit, maximumDistanceSign: -1))
                return true;
            start = end;
        }
        return false;
    }
}
