//=======================================================================
// WideOrientedBox.Sphere.cs
//=======================================================================
// MIT License, Copyright (c) 2024-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

namespace FixedMathSharp.Geometry;

/// <content>
/// Provides high-precision (wide arithmetic) contact generation and 
/// swept-sphere intersection tests between an oriented box and a sphere.
/// </content>
internal static partial class WideOrientedBox
{
    internal static bool DoesSpherePenetrate(
        Vector3d center, FixedQuaternion orientation, Vector3d halfExtents,
        Vector3d sphereCenter, Fixed64 sphereRadius)
    {
        WideRationalBasis3d basis = new(orientation);
        GetPointProjections(sphereCenter, center, basis,
            out Signed320 x, out Signed320 y, out Signed320 z);
        Signed320 gapX = WideArithmetic.SubtractSigned320(
            GetMagnitude(x), GetExtentNumerator(halfExtents.X, basis.Denominator));
        Signed320 gapY = WideArithmetic.SubtractSigned320(
            GetMagnitude(y), GetExtentNumerator(halfExtents.Y, basis.Denominator));
        Signed320 gapZ = WideArithmetic.SubtractSigned320(
            GetMagnitude(z), GetExtentNumerator(halfExtents.Z, basis.Denominator));
        if (sphereRadius == Fixed64.Zero)
            return gapX.Sign < 0 && gapY.Sign < 0 && gapZ.Sign < 0;

        if (gapX.Sign < 0) gapX = default;
        if (gapY.Sign < 0) gapY = default;
        if (gapZ.Sign < 0) gapZ = default;
        // The rational quaternion basis is orthogonal with common scale D.
        // Compare squared local distance against (radius * D)^2, without
        // materializing a world witness, normal, square root or rounded depth.
        // A raw coordinate difference times D uses fewer than 134 bits;
        // its squared sum fits Signed576 throughout the Fixed64 domain.
        Signed576 distanceSquared = WideArithmetic.AddSigned576(
            WideArithmetic.AddSigned576(
                WideArithmetic.MultiplySigned320(gapX, gapX),
                WideArithmetic.MultiplySigned320(gapY, gapY)),
            WideArithmetic.MultiplySigned320(gapZ, gapZ));
        Signed320 radius = GetExtentNumerator(sphereRadius, basis.Denominator);
        return WideArithmetic.SubtractSigned576(
            distanceSquared, WideArithmetic.MultiplySigned320(radius, radius)).Sign < 0;
    }

    internal static bool TryGetSweptSphereIntersectionDistance(
        Vector3d center,
        FixedQuaternion orientation,
        Vector3d halfExtents,
        FixedSegment query,
        Fixed64 sphericalExpansion,
        Fixed64 segmentLength,
        out Fixed64 distance)
    {
        WideRationalBasis3d basis = new(orientation);
        GetPointProjections(
            query.Start,
            center,
            basis,
            out Signed320 startX,
            out Signed320 startY,
            out Signed320 startZ);
        GetPointProjections(
            query.End,
            center,
            basis,
            out Signed320 endX,
            out Signed320 endY,
            out Signed320 endZ);
        Signed192 narrowStartX = Signed192.NarrowValue(startX);
        Signed192 narrowStartY = Signed192.NarrowValue(startY);
        Signed192 narrowStartZ = Signed192.NarrowValue(startZ);
        Signed192 narrowEndX = Signed192.NarrowValue(endX);
        Signed192 narrowEndY = Signed192.NarrowValue(endY);
        Signed192 narrowEndZ = Signed192.NarrowValue(endZ);
        Signed192 extentX = Signed192.NarrowValue(
            GetExtentNumerator(halfExtents.X, basis.Denominator));
        Signed192 extentY = Signed192.NarrowValue(
            GetExtentNumerator(halfExtents.Y, basis.Denominator));
        Signed192 extentZ = Signed192.NarrowValue(
            GetExtentNumerator(halfExtents.Z, basis.Denominator));

        return Geometry.WideFiniteAxisIntersection
            .TryGetSphericallyExpandedProjectedBoxFirstDistance(
                narrowStartX,
                narrowStartY,
                narrowStartZ,
                narrowEndX,
                narrowEndY,
                narrowEndZ,
                extentX,
                extentY,
                extentZ,
                basis.Denominator,
                sphericalExpansion,
                segmentLength,
                out distance);
    }

    internal static bool TryGetSphereContact(
        Vector3d center,
        FixedQuaternion orientation,
        Vector3d halfExtents,
        Vector3d sphereCenter,
        FixedQuaternion sphereRotation,
        Fixed64 sphereRadius,
        out FixedContactAnchors contact)
    {
        if (orientation == FixedQuaternion.Identity)
        {
            if (!TryGetSphereClearance(center.X, sphereCenter.X, halfExtents.X, sphereRadius, out Fixed64 x)
                || !TryGetSphereClearance(center.Y, sphereCenter.Y, halfExtents.Y, sphereRadius, out Fixed64 y)
                || !TryGetSphereClearance(center.Z, sphereCenter.Z, halfExtents.Z, sphereRadius, out Fixed64 z))
            {
                contact = default;
                return false;
            }

            if (HasAtMostOneOutsideAxis(x < Fixed64.Zero, y < Fixed64.Zero, z < Fixed64.Zero))
            {
                contact = GetAxisAlignedFaceContact(center, halfExtents, new Vector3d(x, y, z),
                    sphereCenter, sphereRotation, sphereRadius);
                return true;
            }
        }

        WideRationalBasis3d basis = new(orientation);
        GetPointProjections(
            sphereCenter,
            center,
            basis,
            out Signed320 localX,
            out Signed320 localY,
            out Signed320 localZ);
        Signed320 xExtent = GetExtentNumerator(halfExtents.X, basis.Denominator);
        Signed320 yExtent = GetExtentNumerator(halfExtents.Y, basis.Denominator);
        Signed320 zExtent = GetExtentNumerator(halfExtents.Z, basis.Denominator);
        bool outsideX = WideArithmetic.CompareMagnitude(localX, xExtent) > 0;
        bool outsideY = WideArithmetic.CompareMagnitude(localY, yExtent) > 0;
        bool outsideZ = WideArithmetic.CompareMagnitude(localZ, zExtent) > 0;

        // With at most one outside coordinate, signed clearance to the
        // nearest face gives the exact depth. Edges and corners need a norm.
        if (HasAtMostOneOutsideAxis(outsideX, outsideY, outsideZ))
        {
            return TryGetFaceSphereContact(
                center, orientation, basis, sphereCenter, sphereRotation, sphereRadius,
                localX, localY, localZ, xExtent, yExtent, zExtent, out contact);
        }

        Signed320 boxLocalX = GetClampedNumerator(localX, xExtent, outsideX);
        Signed320 boxLocalY = GetClampedNumerator(localY, yExtent, outsideY);
        Signed320 boxLocalZ = GetClampedNumerator(localZ, zExtent, outsideZ);
        Signed320 denominatorSquared = WideArithmetic.MultiplySigned192(
            basis.Denominator,
            basis.Denominator);
        GetRationalLocalOffsetNumerators(
            basis,
            boxLocalX,
            boxLocalY,
            boxLocalZ,
            out Signed576 boxOffsetX,
            out Signed576 boxOffsetY,
            out Signed576 boxOffsetZ);
        Signed576 deltaX = GetOriginRelativeNumerator(
            sphereCenter.X,
            center.X,
            denominatorSquared,
            boxOffsetX);
        Signed576 deltaY = GetOriginRelativeNumerator(
            sphereCenter.Y,
            center.Y,
            denominatorSquared,
            boxOffsetY);
        Signed576 deltaZ = GetOriginRelativeNumerator(
            sphereCenter.Z,
            center.Z,
            denominatorSquared,
            boxOffsetZ);
        Signed832 squaredDistance = SumSquares(deltaX, deltaY, deltaZ);
        Signed576 scaledRadius = WideArithmetic.MultiplySigned320(
            Signed320.ExtendValue(Signed192.Raw(sphereRadius)),
            denominatorSquared);
        Signed832 squaredRadius = WideArithmetic.MultiplySigned576ToSigned832(
            scaledRadius,
            scaledRadius);
        if (WideArithmetic.SubtractSigned832(squaredDistance, squaredRadius).Sign > 0)
        {
            contact = default;
            return false;
        }

        Vector3d normal = WideNormalization.GetNormalized(deltaX, deltaY, deltaZ);
        Vector3d boxLocalPoint = GetRationalLocalPoint(
            basis,
            boxLocalX,
            boxLocalY,
            boxLocalZ);
        FixedPointAnchor sphereAnchor = GetSphereSurfaceAnchor(
            sphereCenter,
            sphereRotation,
            sphereRadius,
            deltaX,
            deltaY,
            deltaZ);
        Fixed64 depth = GetRoundedRadialDepth(
            sphereRadius,
            squaredDistance,
            denominatorSquared);
        contact = new FixedContactAnchors(
            new FixedPointAnchor(
                center,
                orientation,
                boxLocalPoint),
            sphereAnchor,
            normal,
            depth,
            false);
        return true;
    }

    private static bool HasAtMostOneOutsideAxis(bool x, bool y, bool z) =>
        !((x & y) | (x & z) | (y & z));

    private static bool TryGetSphereClearance(
        Fixed64 center, Fixed64 point, Fixed64 extent, Fixed64 radius, out Fixed64 clearance)
    {
        // An ordered raw difference fits ulong even across the scalar limits.
        // The sum of two nonnegative raw lengths is at most 2^64 - 2.
        ulong distance = point < center
            ? unchecked((ulong)center.m_rawValue - (ulong)point.m_rawValue)
            : unchecked((ulong)point.m_rawValue - (ulong)center.m_rawValue);
        if (distance > (ulong)extent.m_rawValue + (ulong)radius.m_rawValue)
        {
            clearance = default;
            return false;
        }

        // Admission bounds the signed result to [-radius, extent].
        clearance = Fixed64.FromRaw(unchecked(extent.m_rawValue - (long)distance));
        return true;
    }

    private static FixedContactAnchors GetAxisAlignedFaceContact(
        Vector3d center, Vector3d halfExtents, Vector3d clearance,
        Vector3d sphereCenter, FixedQuaternion sphereRotation, Fixed64 sphereRadius)
    {
        // The sole outside face wins. For containment keep X/Y/Z tie order.
        int face = clearance.X <= clearance.Y ? 0 : 1;
        if (clearance.Z < clearance[face])
            face = 2;

        // Only the chosen component can exceed its extent or saturate in
        // subtraction. Its sign is exact and the face replaces its magnitude.
        Vector3d local = sphereCenter - center;
        local[face] = FixedMath.CopySign(halfExtents[face], local[face]);
        Vector3d normal = Vector3d.Zero;
        normal[face] = FixedMath.CopySign(Fixed64.One, local[face]);
        bool clamped = !Fixed64.TryAdd(sphereRadius, clearance[face], out Fixed64 depth);
        return new FixedContactAnchors(
            new FixedPointAnchor(center, FixedQuaternion.Identity, local),
            GetAxisAlignedSphereAnchor(sphereCenter, sphereRotation, sphereRadius, normal),
            normal, clamped ? Fixed64.MaxValue : depth, clamped);
    }

    private static bool TryGetFaceSphereContact(
        Vector3d center,
        FixedQuaternion orientation,
        WideRationalBasis3d basis,
        Vector3d sphereCenter,
        FixedQuaternion sphereRotation,
        Fixed64 sphereRadius,
        Signed320 localX,
        Signed320 localY,
        Signed320 localZ,
        Signed320 xExtent,
        Signed320 yExtent,
        Signed320 zExtent,
        out FixedContactAnchors contact)
    {
        // A sole negative clearance always wins. Inside, preserve X/Y/Z tie order.
        Signed320 xClearance = WideArithmetic.SubtractSigned320(xExtent, GetMagnitude(localX));
        Signed320 yClearance = WideArithmetic.SubtractSigned320(yExtent, GetMagnitude(localY));
        Signed320 zClearance = WideArithmetic.SubtractSigned320(zExtent, GetMagnitude(localZ));
        Signed320 clearance;
        Signed192 x, y, z;
        bool negative;
        if (CompareSigned(xClearance, yClearance) <= 0 && CompareSigned(xClearance, zClearance) <= 0)
        {
            clearance = xClearance;
            localX = GetSignedExtent(localX, xExtent);
            (x, y, z) = (basis.Xx, basis.Xy, basis.Xz);
            negative = localX.Sign < 0;
        }
        else if (CompareSigned(yClearance, zClearance) <= 0)
        {
            clearance = yClearance;
            localY = GetSignedExtent(localY, yExtent);
            (x, y, z) = (basis.Yx, basis.Yy, basis.Yz);
            negative = localY.Sign < 0;
        }
        else
        {
            clearance = zClearance;
            localZ = GetSignedExtent(localZ, zExtent);
            (x, y, z) = (basis.Zx, basis.Zy, basis.Zz);
            negative = localZ.Sign < 0;
        }

        Signed320 depthNumerator = WideArithmetic.AddSigned320(
            GetExtentNumerator(sphereRadius, basis.Denominator), clearance);
        if (depthNumerator.Sign < 0)
        {
            contact = default;
            return false;
        }

        if (negative)
            (x, y, z) = (WideArithmetic.Negate(x), WideArithmetic.Negate(y), WideArithmetic.Negate(z));

        // Outside, the exact center-to-face delta is a positive multiple
        // of this axis. Preserve radial normalization and its rounding.
        Vector3d normal = clearance.Sign < 0
            ? WideNormalization.GetNormalized(ToSigned576(x), ToSigned576(y), ToSigned576(z))
            : GetAxis(x, y, z, basis.Denominator, false);
        Vector3d boxLocalPoint = GetRationalLocalPoint(basis, localX, localY, localZ);
        FixedPointAnchor sphereAnchor = GetSphereSurfaceAnchor(
            sphereCenter, sphereRotation, sphereRadius, ToSigned576(x), ToSigned576(y), ToSigned576(z));
        Signed320 maximumNumerator = WideArithmetic.MultiplySigned192(
            Signed192.Raw(Fixed64.MaxValue),
            basis.Denominator);
        bool depthIsClamped = CompareSigned(
            depthNumerator,
            maximumNumerator) > 0;
        Fixed64 depth;
        if (depthIsClamped)
        {
            depth = Fixed64.MaxValue;
        }
        else
        {
            _ = Fixed64.TryGetSignedRawRatio(
                Signed576.ExtendValue(depthNumerator),
                ToSigned576(basis.Denominator),
                out depth);
        }

        contact = new FixedContactAnchors(
            new FixedPointAnchor(
                center,
                orientation,
                boxLocalPoint),
            sphereAnchor,
            normal,
            depth,
            depthIsClamped);
        return true;
    }

    private static FixedPointAnchor GetAxisAlignedSphereAnchor(
        Vector3d sphereCenter, FixedQuaternion rotation, Fixed64 radius, Vector3d normal)
    {
        // For a cardinal face, the quaternion leaves its axis fixed exactly
        // when its vector part is parallel to the axis. The radial product
        // then has no sub-raw remainder and needs no local projection.
        Vector3d spin = new(rotation.X, rotation.Y, rotation.Z);
        return Vector3d.Cross(normal, spin) == Vector3d.Zero
            ? new FixedPointAnchor(sphereCenter, rotation, Vector3d.Zero, -normal * radius)
            : GetSphereSurfaceAnchor(sphereCenter, rotation, radius,
                ToSigned576(Signed192.Signed(normal.X.Sign())),
                ToSigned576(Signed192.Signed(normal.Y.Sign())),
                ToSigned576(Signed192.Signed(normal.Z.Sign())));
    }

    private static FixedPointAnchor GetSphereSurfaceAnchor(
        Vector3d sphereCenter,
        FixedQuaternion rotation,
        Fixed64 radius,
        Signed576 directionX,
        Signed576 directionY,
        Signed576 directionZ)
    {
        directionX = WideArithmetic.SubtractSigned576(default, directionX);
        directionY = WideArithmetic.SubtractSigned576(default, directionY);
        directionZ = WideArithmetic.SubtractSigned576(default, directionZ);

        WideRationalBasis3d basis = new(rotation);
        Signed576 localX = GetProjectionNumerator(
            directionX,
            directionY,
            directionZ,
            basis.Xx,
            basis.Xy,
            basis.Xz);
        Signed576 localY = GetProjectionNumerator(
            directionX,
            directionY,
            directionZ,
            basis.Yx,
            basis.Yy,
            basis.Yz);
        Signed576 localZ = GetProjectionNumerator(
            directionX,
            directionY,
            directionZ,
            basis.Zx,
            basis.Zy,
            basis.Zz);
        Vector3d localDirection = WideNormalization.GetNormalized(
            localX,
            localY,
            localZ);
        Vector3d roundedOffset = localDirection * radius;
        FixedPointAnchorTerm3d exactTerm =
            FixedPointAnchorTerm3d.CreateRadialSupport(
                localDirection,
                radius,
                roundedOffset);
        return new FixedPointAnchor(
            sphereCenter,
            rotation,
            Vector3d.Zero,
            roundedOffset,
            exactTerm);
    }

    private static Signed576 GetProjectionNumerator(
        Signed576 directionX,
        Signed576 directionY,
        Signed576 directionZ,
        Signed192 axisX,
        Signed192 axisY,
        Signed192 axisZ) =>
        WideArithmetic.AddSigned576(
            WideArithmetic.AddSigned576(
                WideArithmetic.MultiplySigned576(directionX, axisX),
                WideArithmetic.MultiplySigned576(directionY, axisY)),
            WideArithmetic.MultiplySigned576(directionZ, axisZ));

    private static void GetRationalLocalOffsetNumerators(
        WideRationalBasis3d basis,
        Signed320 localX,
        Signed320 localY,
        Signed320 localZ,
        out Signed576 x,
        out Signed576 y,
        out Signed576 z)
    {
        x = GetRationalLocalOffsetNumerator(
            basis.Xx,
            basis.Yx,
            basis.Zx,
            localX,
            localY,
            localZ);
        y = GetRationalLocalOffsetNumerator(
            basis.Xy,
            basis.Yy,
            basis.Zy,
            localX,
            localY,
            localZ);
        z = GetRationalLocalOffsetNumerator(
            basis.Xz,
            basis.Yz,
            basis.Zz,
            localX,
            localY,
            localZ);
    }

    private static Signed576 GetRationalLocalOffsetNumerator(
        Signed192 axisX,
        Signed192 axisY,
        Signed192 axisZ,
        Signed320 localX,
        Signed320 localY,
        Signed320 localZ) =>
        WideArithmetic.AddSigned576(
            WideArithmetic.AddSigned576(
                WideArithmetic.MultiplySigned320(
                    localX,
                    Signed320.ExtendValue(axisX)),
                WideArithmetic.MultiplySigned320(
                    localY,
                    Signed320.ExtendValue(axisY))),
            WideArithmetic.MultiplySigned320(
                localZ,
                Signed320.ExtendValue(axisZ)));

    private static Signed576 GetOriginRelativeNumerator(
        Fixed64 point,
        Fixed64 origin,
        Signed320 denominatorSquared,
        Signed576 offsetNumerator) =>
        WideArithmetic.SubtractSigned576(
            WideArithmetic.MultiplySigned320(
                Signed320.ExtendValue(
                    WideArithmetic.SubtractSigned192(Signed192.Raw(point), Signed192.Raw(origin))),
                denominatorSquared),
            offsetNumerator);

    private static Signed832 SumSquares(
        Signed576 x,
        Signed576 y,
        Signed576 z) =>
        WideArithmetic.AddSigned832(
            WideArithmetic.AddSigned832(
                WideArithmetic.MultiplySigned576ToSigned832(x, x),
                WideArithmetic.MultiplySigned576ToSigned832(y, y)),
            WideArithmetic.MultiplySigned576ToSigned832(z, z));

    private static Fixed64 GetRoundedRadialDepth(
        Fixed64 radius,
        Signed832 squaredDistance,
        Signed320 denominator)
    {
        Signed576 root = WideArithmetic.GetFloorSquareRootOfProduct(
            squaredDistance,
            Signed192.Signed(1L));
        _ = Fixed64.TryGetSignedRawRatio(
            root,
            Signed576.ExtendValue(denominator),
            out Fixed64 roundedDistance);
        Fixed64 depth = radius - roundedDistance;
        CorrectRoundedRadialDepth(
            radius,
            squaredDistance,
            denominator,
            ref depth);
        return depth;
    }

    private static void CorrectRoundedRadialDepth(
        Fixed64 radius,
        Signed832 squaredDistance,
        Signed320 denominator,
        ref Fixed64 depth)
    {
        if (depth > Fixed64.Zero)
        {
            Signed192 lowerMidpoint = WideArithmetic.SubtractSigned192(
                WideArithmetic.AddSigned192(Signed192.Raw(depth), Signed192.Raw(depth)),
                Signed192.Signed(1L));
            int comparison = CompareRadialDepthToTwiceRaw(
                radius,
                squaredDistance,
                denominator,
                lowerMidpoint);
            depth = Fixed64.FromRaw(
                depth.m_rawValue
                - GetLowerMidpointAdjustment(
                    comparison,
                    depth.m_rawValue));
        }

        Signed192 upperMidpoint = WideArithmetic.AddSigned192(
            WideArithmetic.AddSigned192(Signed192.Raw(depth), Signed192.Raw(depth)),
            Signed192.Signed(1L));
        int upperComparison = CompareRadialDepthToTwiceRaw(
            radius,
            squaredDistance,
            denominator,
            upperMidpoint);
        long remainingRaw = radius.m_rawValue - depth.m_rawValue;
        long hasRoom =
            (long)((ulong)(remainingRaw | -remainingRaw) >> 63);
        depth = Fixed64.FromRaw(
            depth.m_rawValue
            + (GetUpperMidpointAdjustment(
                upperComparison,
                depth.m_rawValue) & hasRoom));
    }

    private static long GetLowerMidpointAdjustment(
        int comparison,
        long depthRaw)
    {
        int negative = (int)((uint)comparison >> 31);
        int nonzero = (int)((uint)(comparison | -comparison) >> 31);
        int zero = nonzero ^ 1;
        int oddTie = zero & (int)(depthRaw & 1L);
        return negative | oddTie;
    }

    private static long GetUpperMidpointAdjustment(
        int comparison,
        long depthRaw)
    {
        int positive = (int)((uint)-comparison >> 31);
        int nonzero = (int)((uint)(comparison | -comparison) >> 31);
        int zero = nonzero ^ 1;
        int oddTie = zero & (int)(depthRaw & 1L);
        return positive | oddTie;
    }

    private static int CompareRadialDepthToTwiceRaw(
        Fixed64 radius,
        Signed832 squaredDistance,
        Signed320 denominator,
        Signed192 twiceRaw)
    {
        Signed192 twiceRadius = WideArithmetic.AddSigned192(
            Signed192.Raw(radius),
            Signed192.Raw(radius));
        Signed192 remaining = WideArithmetic.SubtractSigned192(
            twiceRadius,
            twiceRaw);
        Signed576 threshold = WideArithmetic.MultiplySigned320(
            Signed320.ExtendValue(remaining),
            denominator);
        Signed832 thresholdSquared =
            WideArithmetic.MultiplySigned576ToSigned832(threshold, threshold);
        Signed832 fourSquaredDistance = WideArithmetic.AddSigned832(
            WideArithmetic.AddSigned832(squaredDistance, squaredDistance),
            WideArithmetic.AddSigned832(squaredDistance, squaredDistance));
        return WideArithmetic.SubtractSigned832(
            thresholdSquared,
            fourSquaredDistance).Sign;
    }
}
