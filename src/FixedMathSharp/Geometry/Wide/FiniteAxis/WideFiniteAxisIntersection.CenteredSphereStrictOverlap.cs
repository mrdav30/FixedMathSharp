//=======================================================================
// WideFiniteAxisIntersection.CenteredSphereStrictOverlap.cs
//=======================================================================
// MIT License, Copyright (c) 2024-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

namespace FixedMathSharp.Geometry;

/// <content>
/// Exact sphere overlap with local-+Y finite solids, without materializing
/// surface coordinates, distances, normals, or contact anchors.
/// </content>
internal static partial class WideFiniteAxisIntersection
{
    /// <summary>
    /// Tests positive penetration into a centered finite cylinder in its
    /// authoritative rigid frame. Height is positive, radii are nonnegative,
    /// and the quaternion is normalized by the owning collider.
    /// </summary>
    /// <remarks>
    /// A zero-radius sphere penetrates only a strict interior point. A zero-radius
    /// cylinder is a segment and therefore has no strict interior for that case.
    /// </remarks>
    internal static bool DoesCenteredFiniteCylinderPenetrateSphere(
        Vector3d center, FixedQuaternion rotation, Fixed64 height, Fixed64 radius,
        Vector3d sphereCenter, Fixed64 sphereRadius) =>
        DoesCenteredFiniteCylinderOverlapSphere(center, rotation, height, radius, sphereCenter, sphereRadius, strict: true);

    /// <summary>Tests inclusive sphere overlap in the cylinder's authoritative rigid frame.</summary>
    internal static bool DoesCenteredFiniteCylinderOverlapSphere(
        Vector3d center, FixedQuaternion rotation, Fixed64 height, Fixed64 radius,
        Vector3d sphereCenter, Fixed64 sphereRadius) =>
        DoesCenteredFiniteCylinderOverlapSphere(center, rotation, height, radius, sphereCenter, sphereRadius, strict: false);

    private static bool DoesCenteredFiniteCylinderOverlapSphere(
        Vector3d center, FixedQuaternion rotation, Fixed64 height, Fixed64 radius,
        Vector3d sphereCenter, Fixed64 sphereRadius, bool strict)
    {
        // Comparison signs are -1, 0, or 1. Only inclusive overlap admits zero.
        int boundary = strict ? 0 : 1;
        GetFiniteSphereLocalPoint(sphereCenter, center, rotation,
            out Signed192 y, out Signed192 denominator, out Signed320 radialSquared);
        Signed192 extent = Signed192.NarrowProven(WideArithmetic.MultiplySigned192(
            Signed192.Raw(height), denominator));
        Signed192 doubledY = WideArithmetic.AddSigned192(y, y);
        if (doubledY.Sign < 0)
            doubledY = WideArithmetic.SubtractSigned192(default, doubledY);
        Signed192 axialGap = WideArithmetic.SubtractSigned192(doubledY, extent);
        Signed192 scaledRadius = Signed192.NarrowProven(WideArithmetic.MultiplySigned192(
            Signed192.Raw(radius), denominator));
        Signed320 radiusSquared = WideArithmetic.MultiplySigned192(scaledRadius, scaledRadius);
        int radialComparison = WideArithmetic.SubtractSigned320(radialSquared, radiusSquared).Sign;
        if (axialGap.Sign < boundary && radialComparison < boundary)
            return true;
        if (sphereRadius == Fixed64.Zero)
            return false;

        if (axialGap.Sign <= 0)
        {
            // Within the cap interval the exact distance is max(rho-r,0).
            // Comparing rho with r+s avoids the rim radical altogether.
            Signed192 radiusSum = WideArithmetic.AddSigned192(
                Signed192.Raw(radius), Signed192.Raw(sphereRadius));
            Signed192 expandedRadius = Signed192.NarrowProven(
                WideArithmetic.MultiplySigned192(radiusSum, denominator));
            return WideArithmetic.SubtractSigned320(radialSquared,
                WideArithmetic.MultiplySigned192(expandedRadius, expandedRadius)).Sign < boundary;
        }

        Signed192 scaledSphereRadius = Signed192.NarrowProven(WideArithmetic.MultiplySigned192(
            Signed192.Raw(sphereRadius), denominator));
        return CompareSphereDiskDistance(radialSquared, scaledRadius,
            radiusSquared, axialGap, scaledSphereRadius) < boundary;
    }

    /// <summary>
    /// Tests positive penetration into a centered finite cone whose base is at
    /// local -height/2 and apex at +height/2. Height is positive, radii are
    /// nonnegative, and the quaternion is normalized by the owning collider.
    /// </summary>
    /// <remarks>
    /// A zero-radius sphere penetrates only a strict interior point. A zero-radius
    /// cone is a segment and therefore has no strict interior for that case.
    /// </remarks>
    internal static bool DoesCenteredFiniteConePenetrateSphere(
        Vector3d center, FixedQuaternion rotation, Fixed64 height, Fixed64 radius,
        Vector3d sphereCenter, Fixed64 sphereRadius) =>
        DoesCenteredFiniteConeOverlapSphere(center, rotation, height, radius, sphereCenter, sphereRadius, strict: true);

    /// <summary>Tests inclusive sphere overlap in the cone's authoritative rigid frame.</summary>
    internal static bool DoesCenteredFiniteConeOverlapSphere(
        Vector3d center, FixedQuaternion rotation, Fixed64 height, Fixed64 radius,
        Vector3d sphereCenter, Fixed64 sphereRadius) =>
        DoesCenteredFiniteConeOverlapSphere(center, rotation, height, radius, sphereCenter, sphereRadius, strict: false);

    private static bool DoesCenteredFiniteConeOverlapSphere(
        Vector3d center, FixedQuaternion rotation, Fixed64 height, Fixed64 radius,
        Vector3d sphereCenter, Fixed64 sphereRadius, bool strict)
    {
        int boundary = strict ? 0 : 1;
        GetFiniteSphereLocalPoint(sphereCenter, center, rotation,
            out Signed192 y, out Signed192 denominator, out Signed320 radialSquared);
        Signed192 h = Signed192.Raw(height);
        Signed192 r = Signed192.Raw(radius);
        Signed192 extent = Signed192.NarrowProven(WideArithmetic.MultiplySigned192(h, denominator));
        Signed192 doubledY = WideArithmetic.AddSigned192(y, y);
        Signed192 aboveBase = WideArithmetic.AddSigned192(doubledY, extent);
        Signed192 belowApex = WideArithmetic.SubtractSigned192(extent, doubledY);
        Signed192 heightSquared = Signed192.NarrowProven(WideArithmetic.MultiplySigned192(h, h));
        Signed192 radiusSquared = Signed192.NarrowProven(WideArithmetic.MultiplySigned192(r, r));
        Signed320 apexAxialSquared = WideArithmetic.MultiplySigned192(belowApex, belowApex);
        Signed576 radialHeightSquared = WideArithmetic.MultiplySigned576(
            WideArithmetic.MultiplySigned320(radialSquared, heightSquared), 4L);
        if (aboveBase.Sign > -boundary && belowApex.Sign > -boundary
            && WideArithmetic.SubtractSigned576(radialHeightSquared,
                WideArithmetic.MultiplySigned320(apexAxialSquared, radiusSquared)).Sign < boundary)
        {
            return true;
        }
        if (sphereRadius == Fixed64.Zero)
            return false;

        Signed192 scaledRadius = Signed192.NarrowProven(WideArithmetic.MultiplySigned192(r, denominator));
        Signed192 scaledSphereRadius = Signed192.NarrowProven(WideArithmetic.MultiplySigned192(
            Signed192.Raw(sphereRadius), denominator));
        if (CompareSphereDiskDistance(radialSquared, scaledRadius,
                WideArithmetic.MultiplySigned192(scaledRadius, scaledRadius),
                aboveBase, scaledSphereRadius) < boundary)
        {
            return true;
        }
        // Below the base, its disk (including the rim) is the nearest feature.
        if (aboveBase.Sign <= 0)
            return false;

        Signed192 sideSquared = WideArithmetic.AddSigned192(heightSquared, radiusSquared);
        Signed320 parameter = WideArithmetic.AddSigned320(
            WideArithmetic.MultiplySigned192(h, aboveBase),
            WideArithmetic.MultiplySigned192(
                WideArithmetic.AddSigned192(radiusSquared, radiusSquared), denominator));
        Signed320 parameterRadical = Signed320.ExtendValue(WideArithmetic.SubtractSigned192(
            default, WideArithmetic.AddSigned192(r, r)));
        // Side projection from the base rim: h*(2*y+h*D)+2*r*r*D-2*r*sqrt(Q).
        if (CompareFiniteSphereRadical(Signed576.ExtendValue(parameter),
                parameterRadical, radialSquared) <= 0)
        {
            return false; // The base-disk test already covered the shared rim.
        }
        Signed320 endpoint = WideArithmetic.MultiplySigned192(
            WideArithmetic.AddSigned192(sideSquared, sideSquared), denominator);
        if (CompareFiniteSphereRadical(Signed576.ExtendValue(
                WideArithmetic.SubtractSigned320(parameter, endpoint)),
                parameterRadical, radialSquared) >= 0)
        {
            Signed320 apexDistance = WideArithmetic.AddSigned320(
                TwiceFiniteSphereValue(TwiceFiniteSphereValue(radialSquared)), apexAxialSquared);
            Signed320 sphereBound = TwiceFiniteSphereValue(TwiceFiniteSphereValue(
                WideArithmetic.MultiplySigned192(scaledSphereRadius, scaledSphereRadius)));
            return WideArithmetic.SubtractSigned320(apexDistance, sphereBound).Sign < boundary;
        }

        // Interior side: [2*h*sqrt(Q) - r*(h*D-2*y)]^2
        // compared against 4*(s*D)^2*(h*h+r*r).
        Signed320 offset = WideArithmetic.MultiplySigned192(r,
            WideArithmetic.SubtractSigned192(default, belowApex));
        Signed576 rational = WideArithmetic.AddSigned576(radialHeightSquared,
            WideArithmetic.MultiplySigned320(offset, offset));
        Signed576 bound = WideArithmetic.MultiplySigned320(
            WideArithmetic.MultiplySigned192(scaledSphereRadius, scaledSphereRadius), sideSquared);
        rational = WideArithmetic.SubtractSigned576(rational,
            WideArithmetic.MultiplySigned576(bound, 4L));
        Signed576 coefficient = WideArithmetic.MultiplySigned576(
            WideArithmetic.MultiplySigned320(offset, h), 4L);
        // The coefficient is below 2^261; narrowing does not discard any value.
        return CompareFiniteSphereRadical(rational, Signed320.NarrowValue(coefficient), radialSquared) < boundary;
    }

    private static void GetFiniteSphereLocalPoint(
        Vector3d point, Vector3d center, FixedQuaternion rotation,
        out Signed192 y, out Signed192 denominator, out Signed320 radialSquared)
    {
        WideOrientedBox.GetRelativeLocalPointNumerators(point, center, rotation,
            out Signed192 x, out y, out Signed192 z, out denominator);
        radialSquared = WideArithmetic.AddSigned320(
            WideArithmetic.MultiplySigned192(x, x), WideArithmetic.MultiplySigned192(z, z));
    }

    private static int CompareSphereDiskDistance(
        Signed320 radialSquared, Signed192 scaledRadius, Signed320 radiusSquared,
        Signed192 doubledAxialDistance, Signed192 scaledSphereRadius)
    {
        Signed320 axialSquared = WideArithmetic.MultiplySigned192(
            doubledAxialDistance, doubledAxialDistance);
        Signed320 sphereBound = TwiceFiniteSphereValue(TwiceFiniteSphereValue(
            WideArithmetic.MultiplySigned192(scaledSphereRadius, scaledSphereRadius)));
        if (WideArithmetic.SubtractSigned320(radialSquared, radiusSquared).Sign <= 0)
            return WideArithmetic.SubtractSigned320(axialSquared, sphereBound).Sign;

        Signed320 rational = WideArithmetic.SubtractSigned320(
            WideArithmetic.AddSigned320(axialSquared,
                TwiceFiniteSphereValue(TwiceFiniteSphereValue(
                    WideArithmetic.AddSigned320(radialSquared, radiusSquared)))), sphereBound);
        Signed192 negativeRadius = WideArithmetic.SubtractSigned192(default, scaledRadius);
        Signed320 coefficient = TwiceFiniteSphereValue(TwiceFiniteSphereValue(
            TwiceFiniteSphereValue(Signed320.ExtendValue(negativeRadius))));
        return CompareFiniteSphereRadical(Signed576.ExtendValue(rational), coefficient, radialSquared);
    }

    private static Signed320 TwiceFiniteSphereValue(Signed320 value) =>
        WideArithmetic.AddSigned320(value, value);

    private static int CompareFiniteSphereRadical(
        Signed576 rational, Signed320 coefficient, Signed320 radicand)
    {
        int rationalSign = rational.Sign;
        int coefficientSign = radicand.IsZero ? 0 : coefficient.Sign;
        if (rationalSign == 0)
            return coefficientSign;
        if (coefficientSign == 0 || coefficientSign == rationalSign)
            return rationalSign;

        // A normalized quaternion has D < 2^66, including its normalization
        // tolerance. Orthogonality bounds full-domain
        // projected numerators below 2^131, hence Q below 2^263. The largest
        // cone rational is below 2^394 and its radical coefficient below 2^261.
        // Thus both squared comparison terms fit below 2^788, within Signed832.
        Signed832 rationalSquared = WideArithmetic.MultiplySigned576ToSigned832(rational, rational);
        Signed576 coefficientSquared = WideArithmetic.MultiplySigned320(coefficient, coefficient);
        Signed832 radicalSquared = WideArithmetic.MultiplySigned576ToSigned832(coefficientSquared, radicand);
        int comparison = WideArithmetic.SubtractSigned832(rationalSquared, radicalSquared).Sign;
        return comparison == 0 ? 0 : comparison > 0 ? rationalSign : coefficientSign;
    }
}
