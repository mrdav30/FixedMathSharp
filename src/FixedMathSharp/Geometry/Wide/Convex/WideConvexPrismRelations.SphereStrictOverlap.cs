//=======================================================================
// WideConvexPrismRelations.SphereStrictOverlap.cs
//=======================================================================
// MIT License, Copyright (c) 2024-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license and copyright details.
//=======================================================================

using System;

namespace FixedMathSharp.Geometry;

/// <content>Classifies strict sphere overlap with convex prisms before rounding.</content>
internal static partial class WideConvexPrismRelations
{
    /// <summary>Tests whether the interior of a sphere reaches a convex prism.</summary>
    /// <remarks>The footprint is nonempty, and the radius and half thickness are nonnegative.</remarks>
    internal static bool DoesSpherePenetrateConvexPrism(Vector3d center, Fixed64 radius,
        Vector3d prismOrigin, Fixed64 prismRotation, ReadOnlySpan<Vector2d> prismLocalOffsets,
        Fixed64 prismHalfThickness)
    {
        // The prism is the product of its horizontal footprint and height
        // interval. Each component contributes independently to distance².
        Signed192 gap = WideArithmetic.SubtractSigned192(
            WideArithmetic.Absolute(WideArithmetic.Difference(center.Y, prismOrigin.Y)),
            Signed192.Raw(prismHalfThickness));
        Signed192 rawRadius = Signed192.Raw(radius);
        Signed320 remainingSquared = WideArithmetic.MultiplySigned192(rawRadius, rawRadius);
        if (gap.Sign > 0)
            remainingSquared = WideArithmetic.SubtractSigned320(
                remainingSquared, WideArithmetic.MultiplySigned192(gap, gap));

        // Equality is contact, even when the projection is inside the footprint.
        return remainingSquared.Sign > 0 && WideConvex2dRelations.IsPointWithinSquaredDistanceOfConvex(
            new Vector2d(center.X, center.Z), new Vector2d(prismOrigin.X, prismOrigin.Z), prismRotation,
            prismLocalOffsets, remainingSquared, Fixed64.One);
    }
}
