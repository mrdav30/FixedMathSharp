//=======================================================================
// WideOrientedBox.CapsuleSlab.cs
//=======================================================================
// MIT License, Copyright (c) 2024-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;

namespace FixedMathSharp.Geometry;

/// <content>
/// Wide-precision contact generation between an oriented box and a capsule-slab pair.
/// </content>
internal static partial class WideOrientedBox
{
    internal static bool TryGetCenteredCapsuleSlabContact(
        Vector3d center,
        FixedQuaternion orientation,
        Vector3d halfExtents,
        Vector3d slabCenter,
        Fixed64 capsuleFrameRotation,
        Vector2d localCapsuleAxisDirection,
        Fixed64 capsuleAxisLength,
        Fixed64 capsuleRadius,
        Fixed64 slabHalfThickness,
        out FixedContactAnchors contact)
    {
        _ = Vector2d.TryRotate(
            localCapsuleAxisDirection,
            capsuleFrameRotation,
            out Vector2d capsuleAxisDirection);
        WideRationalBasis3d basis = new(orientation);
        // In the identity/cardinal case, the first three axes also cover
        // every later box and cross axis.
        bool boxAxesCovered = orientation == FixedQuaternion.Identity
            && ((capsuleAxisDirection.X == Fixed64.Zero) != (capsuleAxisDirection.Y == Fixed64.Zero));
        if (boxAxesCovered && IsInsideBoxFootprint(center, slabCenter, halfExtents))
        {
            if (!TryGetInsideCardinalCapsuleSlabDepth(
                    center, halfExtents, slabCenter, capsuleAxisDirection, capsuleAxisLength,
                    capsuleRadius, slabHalfThickness, out WideAxis3 axis, out Fixed64 depth, out bool clamped))
            {
                contact = default;
                return false;
            }

            contact = MaterializeCapsuleSlabContact(
                center, orientation, halfExtents, basis, slabCenter, capsuleFrameRotation, localCapsuleAxisDirection,
                capsuleAxisLength, capsuleRadius, slabHalfThickness, axis, depth, clamped);
            return true;
        }

        Signed320 commonDenominatorWide = WideArithmetic.MultiplySigned192(
            basis.Denominator,
            Signed192.Raw(Fixed64.Two));
        // A normalized quaternion bounds the squared-component sum to roughly
        // 2^64 raw units; applying the Q32.32 factor for two remains below 100
        // signed bits.
        Signed192 commonDenominator = new(
            commonDenominatorWide.Word2,
            commonDenominatorWide.Word1,
            commonDenominatorWide.Word0);
        var best = default(RadialPenetration);
        WideAxis3 up = new(default, Signed320.One, default);
        if (!TryKeepCapsuleSlabAxis(
                up,
                center,
                halfExtents,
                basis,
                commonDenominator,
                slabCenter,
                capsuleAxisDirection,
                capsuleAxisLength,
                capsuleRadius,
                slabHalfThickness,
                ref best))
        {
            contact = default;
            return false;
        }

        Span<RationalAxis3> boxAxes = stackalloc RationalAxis3[3]
        {
            new(basis.Xx, basis.Xy, basis.Xz),
            new(basis.Yx, basis.Yy, basis.Yz),
            new(basis.Zx, basis.Zy, basis.Zz),
        };
        WideAxis3 capsuleAxis = new(
            Signed320.ExtendValue(Signed192.Raw(capsuleAxisDirection.X)),
            default,
            Signed320.ExtendValue(Signed192.Raw(capsuleAxisDirection.Y)));
        WideAxis3 capsuleNormal = new(
            Signed320.ExtendValue(Signed192.Raw(capsuleAxisDirection.Y)),
            default,
            Signed320.ExtendValue(
                WideArithmetic.SubtractSigned192(
                    default,
                    Signed192.Raw(capsuleAxisDirection.X))));
        if (!TryKeepCapsuleSlabAxis(
                capsuleAxis,
                center,
                halfExtents,
                basis,
                commonDenominator,
                slabCenter,
                capsuleAxisDirection,
                capsuleAxisLength,
                capsuleRadius,
                slabHalfThickness,
                ref best)
            || !TryKeepCapsuleSlabAxis(
                capsuleNormal,
                center,
                halfExtents,
                basis,
                commonDenominator,
                slabCenter,
                capsuleAxisDirection,
                capsuleAxisLength,
                capsuleRadius,
                slabHalfThickness,
                ref best))
        {
            contact = default;
            return false;
        }

        int boxAxisCount = boxAxesCovered ? 0 : boxAxes.Length;
        for (int index = 0; index < boxAxisCount; index++)
        {
            WideAxis3 boxAxis = boxAxes[index].ToWide();
            if (!TryKeepCapsuleSlabAxis(
                    boxAxis,
                    center,
                    halfExtents,
                    basis,
                    commonDenominator,
                    slabCenter,
                    capsuleAxisDirection,
                    capsuleAxisLength,
                    capsuleRadius,
                    slabHalfThickness,
                    ref best))
            {
                contact = default;
                return false;
            }
            if (!TryKeepCapsuleSlabAxis(
                    CrossWithUp(boxAxis),
                    center,
                    halfExtents,
                    basis,
                    commonDenominator,
                    slabCenter,
                    capsuleAxisDirection,
                    capsuleAxisLength,
                    capsuleRadius,
                    slabHalfThickness,
                    ref best))
            {
                contact = default;
                return false;
            }
            if (!TryKeepCapsuleSlabAxis(
                    CrossWithPlanarEdge(
                        boxAxes[index],
                        Signed192.Raw(capsuleAxisDirection.X),
                        Signed192.Raw(capsuleAxisDirection.Y)),
                    center,
                    halfExtents,
                    basis,
                    commonDenominator,
                    slabCenter,
                    capsuleAxisDirection,
                    capsuleAxisLength,
                    capsuleRadius,
                    slabHalfThickness,
                    ref best))
            {
                contact = default;
                return false;
            }
        }

        // A vertical local Y axis makes the upper and lower corners project to
        // identical X/Z points. A zero-length core has one projected endpoint.
        // Retain the first occurrence of each axis to preserve contact ties.
        bool localYIsVertical = basis.Yx.IsZero && basis.Yz.IsZero;
        int lastEndpointSign = capsuleAxisLength == Fixed64.Zero ? -1 : 1;
        for (int cornerIndex = 0;
            cornerIndex < FixedOrientedBox.CornerCount;
            cornerIndex++)
        {
            if (localYIsVertical && (cornerIndex & 2) != 0)
                continue;
            Vector3d localCorner = new(
                (cornerIndex & 1) == 0 ? -halfExtents.X : halfExtents.X,
                (cornerIndex & 2) == 0 ? -halfExtents.Y : halfExtents.Y,
                (cornerIndex & 4) == 0 ? -halfExtents.Z : halfExtents.Z);
            for (int endpointSign = -1; endpointSign <= lastEndpointSign; endpointSign += 2)
            {
                WideAxis3 endpointAxis = GetCornerToCapsuleEndpointAxis(
                    center,
                    slabCenter,
                    basis,
                    localCorner,
                    capsuleAxisDirection,
                    capsuleAxisLength,
                    endpointSign);
                if (!TryKeepCapsuleSlabAxis(
                        endpointAxis,
                        center,
                        halfExtents,
                        basis,
                        commonDenominator,
                        slabCenter,
                        capsuleAxisDirection,
                        capsuleAxisLength,
                        capsuleRadius,
                        slabHalfThickness,
                        ref best))
                {
                    contact = default;
                    return false;
                }
            }
        }

        contact = MaterializeCapsuleSlabContact(
            center, orientation, halfExtents, basis, slabCenter, capsuleFrameRotation, localCapsuleAxisDirection,
            capsuleAxisLength, capsuleRadius, slabHalfThickness, best.Negate ? -best.Axis : best.Axis,
            best.Depth, best.DepthIsClamped);
        return true;
    }

    private static bool TryGetInsideCardinalCapsuleSlabDepth(
        Vector3d center, Vector3d halfExtents, Vector3d slabCenter, Vector2d direction,
        Fixed64 coreLength, Fixed64 radius, Fixed64 halfThickness,
        out WideAxis3 axis, out Fixed64 depth, out bool clamped)
    {
        // Inside the closed footprint, the two planar margins are nonnegative.
        // The triangle inequality bounds every corner depth below by the
        // smaller cardinal depth, even after flooring the planar roots.
        // In cardinal directions both roots are exact and axis length cancels.
        Signed192 up = GetCardinalDepthNumerator(center.Y, slabCenter.Y, halfExtents.Y, halfThickness);
        if (up.Sign < 0)
        {
            axis = default;
            depth = default;
            clamped = false;
            return false;
        }

        Signed192 x = GetCardinalDepthNumerator(center.X, slabCenter.X, halfExtents.X, radius);
        Signed192 z = GetCardinalDepthNumerator(center.Z, slabCenter.Z, halfExtents.Z, radius);
        bool alongZ = direction.X == Fixed64.Zero;
        Fixed64 directionComponent = alongZ ? direction.Y : direction.X;
        Signed192 component = Signed192.Raw(directionComponent);
        Signed192 core = WideArithmetic.Absolute(Fixed64.GetExactRawProduct(directionComponent, coreLength));
        Signed192 axial = WideArithmetic.AddSigned192(alongZ ? z : x, core);
        Signed192 transverse = alongZ ? x : z;
        Signed192 best = up;
        axis = new(default, Signed320.One, default);
        if (slabCenter.Y < center.Y)
            axis = -axis;

        // Rounding and clamping are monotone. The exact minimum preserves the
        // general pass's tie order: world up, capsule axis, then its normal.
        if (WideArithmetic.CompareMagnitude(axial, best) < 0)
        {
            best = axial;
            axis = alongZ
                ? new(default, default, OrientCardinalComponent(component, center.Z, slabCenter.Z))
                : new(OrientCardinalComponent(component, center.X, slabCenter.X), default, default);
        }
        if (WideArithmetic.CompareMagnitude(transverse, best) < 0)
        {
            best = transverse;
            axis = alongZ
                ? new(OrientCardinalComponent(component, center.X, slabCenter.X), default, default)
                : new(default, default, OrientCardinalComponent(WideArithmetic.Negate(component), center.Z, slabCenter.Z));
        }

        clamped = !Fixed64.TryGetSignedRawRatio(best, Signed192.Raw(Fixed64.Two), out depth);
        if (clamped)
            depth = Fixed64.MaxValue;
        return true;
    }

    private static Signed192 GetCardinalDepthNumerator(Fixed64 center, Fixed64 slab, Fixed64 extent, Fixed64 padding)
    {
        Signed192 delta = WideArithmetic.SubtractSigned192(Signed192.Raw(slab), Signed192.Raw(center));
        Signed192 span = WideArithmetic.AddSigned192(Signed192.Raw(extent), Signed192.Raw(padding));
        Signed192 margin = WideArithmetic.SubtractSigned192(span, WideArithmetic.Absolute(delta));
        // Use twice the Q32.32 unit as the shared divisor to retain fractions
        // of a raw unit until the winning depth is materialized.
        Signed192 scaled = WideArithmetic.ShiftLeftSigned192By32(margin);
        return WideArithmetic.AddSigned192(scaled, scaled);
    }

    private static Signed320 OrientCardinalComponent(Signed192 component, Fixed64 center, Fixed64 slab) =>
        Signed320.ExtendValue((component.Sign < 0 ? slab > center : slab < center)
            ? WideArithmetic.Negate(component) : component);

    private static FixedContactAnchors MaterializeCapsuleSlabContact(
        Vector3d center, FixedQuaternion orientation, Vector3d halfExtents, WideRationalBasis3d basis,
        Vector3d slabCenter, Fixed64 capsuleFrameRotation, Vector2d localCapsuleAxisDirection,
        Fixed64 capsuleAxisLength, Fixed64 capsuleRadius, Fixed64 slabHalfThickness, WideAxis3 orientedAxis,
        Fixed64 depth, bool clamped)
    {
        Vector3d normal = WideNormalization.GetNormalized(
            Signed576.ExtendValue(orientedAxis.X),
            Signed576.ExtendValue(orientedAxis.Y),
            Signed576.ExtendValue(orientedAxis.Z));
        Vector3d boxLocalPoint =
            GetLocalAxisSupportPoint(basis, halfExtents, orientedAxis);
        FixedPointAnchor slabAnchor = GetCapsuleSlabSupportAnchor(
            slabCenter,
            capsuleFrameRotation,
            localCapsuleAxisDirection,
            orientedAxis,
            capsuleAxisLength,
            capsuleRadius,
            slabHalfThickness);
        return new FixedContactAnchors(
            new FixedPointAnchor(center, orientation, boxLocalPoint),
            slabAnchor,
            normal,
            depth,
            clamped);
    }

    private static bool IsInsideBoxFootprint(Vector3d boxCenter, Vector3d slabCenter, Vector3d halfExtents) =>
        Fixed64.TrySubtract(slabCenter.X, boxCenter.X, out Fixed64 x)
        && x >= -halfExtents.X && x <= halfExtents.X
        && Fixed64.TrySubtract(slabCenter.Z, boxCenter.Z, out Fixed64 z)
        && z >= -halfExtents.Z && z <= halfExtents.Z;

    private static bool TryKeepCapsuleSlabAxis(
        WideAxis3 axis,
        Vector3d boxCenter,
        Vector3d halfExtents,
        WideRationalBasis3d basis,
        Signed192 commonDenominator,
        Vector3d slabCenter,
        Vector2d capsuleAxisDirection,
        Fixed64 capsuleAxisLength,
        Fixed64 capsuleRadius,
        Fixed64 slabHalfThickness,
        ref RadialPenetration best)
    {
        // World up runs first. Later vertical axes scale the projection and its
        // exact integer length equally, so they cannot separate or win a tie.
        if (axis.X.IsZero && axis.Z.IsZero && best.HasValue)
            return true;

        Signed576 boxRadius = GetBoxProjectionRadiusNumerator(
            axis,
            halfExtents,
            basis);
        Signed576 centerProjection = WideRigidProjection.GetWorldOriginDifferenceProjection(
            slabCenter,
            boxCenter,
            axis);
        bool negate = centerProjection.Sign < 0;
        Signed576 centerMagnitude = GetMagnitude(centerProjection);
        Signed576 verticalRadius = WideArithmetic.MultiplySigned576(
            Signed576.ExtendValue(GetMagnitude(axis.Y)),
            Signed192.Raw(slabHalfThickness));
        Signed576 baseRational = WideArithmetic.AddSigned576(
            boxRadius,
            WideArithmetic.MultiplySigned576(
                WideArithmetic.SubtractSigned576(
                    verticalRadius,
                    centerMagnitude),
                basis.Denominator));
        Signed576 rational = WideArithmetic.MultiplySigned576(
            baseRational,
            Signed192.Raw(Fixed64.Two));
        Signed576 alignment = GetMagnitude(
            GetPlanarAxisProjection(axis, capsuleAxisDirection));
        rational = WideArithmetic.AddSigned576(
            rational,
            WideArithmetic.MultiplySigned576(
                WideArithmetic.MultiplySigned576(
                    alignment,
                    Signed192.Raw(capsuleAxisLength)),
                basis.Denominator));

        Signed576 planarSquared = WideArithmetic.AddSigned576(
            WideArithmetic.MultiplySigned320(axis.X, axis.X),
            WideArithmetic.MultiplySigned320(axis.Z, axis.Z));
        Signed320 radiusSquared = WideArithmetic.MultiplySigned192(
            Signed192.Raw(capsuleRadius),
            Signed192.Raw(capsuleRadius));
        Signed832 radialSquared = WideArithmetic.MultiplySigned576ToSigned832(
            Signed576.ExtendValue(radiusSquared),
            planarSquared);
        if (rational.Sign < 0
            && !IsRadicalAtLeastRatio(
                radialSquared,
                WideArithmetic.SubtractSigned576(default, rational),
                commonDenominator))
        {
            return false;
        }

        Signed576 squaredAxisLength = axis.SquaredLength;
        GetRadialDepth(
            rational,
            radialSquared,
            squaredAxisLength,
            commonDenominator,
            out Fixed64 depth,
            out bool depthIsClamped);
        if (!best.HasValue
            || depth < best.Depth
            || (depth == best.Depth
                && CompareCapsuleSlabAxisDepth(
                    axis,
                    rational,
                    radialSquared,
                    squaredAxisLength,
                    commonDenominator,
                    capsuleRadius,
                    best) < 0))
        {
            best = new RadialPenetration(
                axis,
                negate,
                depth,
                depthIsClamped,
                rational,
                radialSquared,
                ToSigned576(Signed192.Signed(1L)),
                squaredAxisLength);
        }
        return true;
    }

    private static int CompareCapsuleSlabAxisDepth(
        in WideAxis3 axis, Signed576 rational, Signed832 radialSquared, Signed576 axisSquared,
        Signed192 commonDenominator, Fixed64 capsuleRadius, in RadialPenetration best)
    {
        bool bestIsPlanar = best.Axis.Y.IsZero;
        if (axis.Y.IsZero && (bestIsPlanar || best.RadialNumerator.IsZero))
        {
            // Normalization gives every planar axis the same radial contribution.
            // Cancel it on both sides, or move it into the zero-radial depth's
            // numerator. Its axis is vertical unless the capsule radius is zero.
            Signed576 right = bestIsPlanar ? best.Rational : WideArithmetic.SubtractSigned576(
                best.Rational,
                WideArithmetic.MultiplySigned320(
                    WideArithmetic.MultiplySigned192(commonDenominator, Signed192.Raw(capsuleRadius)),
                    GetMagnitude(best.Axis.Y)));
            Span<ulong> leftWords = stackalloc ulong[9];
            Span<ulong> rightWords = stackalloc ulong[9];
            Span<ulong> leftAxisWords = stackalloc ulong[9];
            Span<ulong> rightAxisWords = stackalloc ulong[9];
            WideArithmetic.GetMagnitude(rational, leftWords);
            WideArithmetic.GetMagnitude(right, rightWords);
            WideArithmetic.GetMagnitude(axisSquared, leftAxisWords);
            WideArithmetic.GetMagnitude(best.AxisSquared, rightAxisWords);
            return WideArithmetic.CompareSignedNormalizedMagnitudes(
                leftWords, rational.Sign, leftAxisWords, rightWords, right.Sign, rightAxisWords);
        }

        return WideArithmetic.CompareRadialProjectionDepths(
            rational, radialSquared, ToSigned576(Signed192.Signed(1L)), axisSquared,
            best.Rational, best.RadialNumerator, best.RadialDenominator, best.AxisSquared, commonDenominator);
    }

    private static Signed576 GetPlanarAxisProjection(
        WideAxis3 axis,
        Vector2d planarDirection) =>
        WideArithmetic.AddSigned576(
            WideArithmetic.MultiplySigned576(
                Signed576.ExtendValue(axis.X),
                Signed192.Raw(planarDirection.X)),
            WideArithmetic.MultiplySigned576(
                Signed576.ExtendValue(axis.Z),
                Signed192.Raw(planarDirection.Y)));

    private static WideAxis3 GetCornerToCapsuleEndpointAxis(
        Vector3d boxCenter,
        Vector3d capsuleCenter,
        WideRationalBasis3d basis,
        Vector3d localCorner,
        Vector2d capsuleAxisDirection,
        Fixed64 capsuleAxisLength,
        int endpointSign)
    {
        Signed320 cornerX = GetLocalOffsetNumerator(
            basis.Xx,
            basis.Yx,
            basis.Zx,
            localCorner);
        Signed320 cornerZ = GetLocalOffsetNumerator(
            basis.Xz,
            basis.Yz,
            basis.Zz,
            localCorner);
        Signed192 twiceScale = Signed192.Raw(Fixed64.Two);
        Signed576 centerX = WideArithmetic.MultiplySigned576(
            Signed576.ExtendValue(
                WideArithmetic.MultiplySigned192(
                    WideArithmetic.SubtractSigned192(
                        Signed192.Raw(capsuleCenter.X),
                        Signed192.Raw(boxCenter.X)),
                    basis.Denominator)),
            twiceScale);
        Signed576 centerZ = WideArithmetic.MultiplySigned576(
            Signed576.ExtendValue(
                WideArithmetic.MultiplySigned192(
                    WideArithmetic.SubtractSigned192(
                        Signed192.Raw(capsuleCenter.Z),
                        Signed192.Raw(boxCenter.Z)),
                    basis.Denominator)),
            twiceScale);
        Signed576 endpointX = WideArithmetic.MultiplySigned576(
            WideArithmetic.MultiplySigned576(
                Signed576.ExtendValue(
                    Signed320.ExtendValue(
                        Signed192.Raw(capsuleAxisDirection.X))),
                Signed192.Signed(
                    endpointSign * capsuleAxisLength.m_rawValue)),
            basis.Denominator);
        Signed576 endpointZ = WideArithmetic.MultiplySigned576(
            WideArithmetic.MultiplySigned576(
                Signed576.ExtendValue(
                    Signed320.ExtendValue(
                        Signed192.Raw(capsuleAxisDirection.Y))),
                Signed192.Signed(
                    endpointSign * capsuleAxisLength.m_rawValue)),
            basis.Denominator);
        Signed576 cornerXWide = WideArithmetic.MultiplySigned576(
            Signed576.ExtendValue(cornerX),
            twiceScale);
        Signed576 cornerZWide = WideArithmetic.MultiplySigned576(
            Signed576.ExtendValue(cornerZ),
            twiceScale);
        // A full-domain center difference multiplied by a normalized quaternion
        // basis and the Q32.32 factor for two uses at most 165 signed bits.
        return new WideAxis3(
            Signed320.NarrowValue(WideArithmetic.SubtractSigned576(
                WideArithmetic.AddSigned576(centerX, endpointX),
                cornerXWide)),
            default,
            Signed320.NarrowValue(WideArithmetic.SubtractSigned576(
                WideArithmetic.AddSigned576(centerZ, endpointZ),
                cornerZWide)));
    }

    private static FixedPointAnchor GetCapsuleSlabSupportAnchor(
        Vector3d slabCenter,
        Fixed64 capsuleFrameRotation,
        Vector2d localCapsuleAxisDirection,
        WideAxis3 boxToSlabAxis,
        Fixed64 capsuleAxisLength,
        Fixed64 capsuleRadius,
        Fixed64 slabHalfThickness)
    {
        Vector2d localTowardBox = GetLocalPlanarSupportDirection(
            boxToSlabAxis,
            capsuleFrameRotation);
        FixedPointAnchor2d planar =
            FixedSegment2d.GetCenteredCapsuleSupportAnchor(
                Vector2d.Zero,
                capsuleFrameRotation,
                localCapsuleAxisDirection,
                capsuleAxisLength,
                capsuleRadius,
                localTowardBox);
        return new FixedPointAnchor(
            slabCenter,
            FixedQuaternion.FromAxisAngle(
                Vector3d.Up,
                -capsuleFrameRotation),
            new Vector3d(
                planar.LocalPoint.X,
                boxToSlabAxis.Y.Sign >= 0
                    ? -slabHalfThickness
                    : slabHalfThickness,
                planar.LocalPoint.Y),
            new Vector3d(
                planar.LocalDisplacement.X,
                Fixed64.Zero,
                planar.LocalDisplacement.Y),
            FixedPointAnchorTerm3d.LiftPlanarXZ(
                planar.ExactLocalTerm));
    }
}
