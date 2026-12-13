//=======================================================================
// WideFiniteAxisIntersection.CenteredConePairStrictOverlap.cs
//=======================================================================
// MIT License, Copyright (c) 2024-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license and copyright details.
//=======================================================================

using System;
using System.Buffers.Binary;
using System.Diagnostics;
using System.Numerics;

namespace FixedMathSharp.Geometry;

/// <content>
/// Classifies strict finite cone pairs without rounded contact witnesses.
/// </content>
internal static partial class WideFiniteAxisIntersection
{
    /// <summary>
    /// Tests interior overlap of positive-height, positive-radius cones in
    /// normalized rigid frames, with apexes at local +height/2.
    /// </summary>
    internal static bool DoesCenteredFiniteConesPenetrate(
        Vector3d firstCenter, FixedQuaternion firstRotation, Fixed64 firstHeight, Fixed64 firstRadius,
        Vector3d secondCenter, FixedQuaternion secondRotation, Fixed64 secondHeight, Fixed64 secondRadius)
    {
        WideRationalBasis3d firstBasis = new(firstRotation);
        WideRationalBasis3d secondBasis = new(secondRotation);
        WideRationalBasis3d relative = WideRationalBasis3d.CreateRelative(firstBasis, secondBasis);
        if (relative.Yx.IsZero && relative.Yz.IsZero)
        {
            return DoesParallelConePairPenetrate(firstCenter, firstRotation, firstHeight, firstRadius,
                secondCenter, secondHeight, secondRadius, relative.Yy.Sign);
        }

        if (DoesCenteredFiniteConePenetrateSphere(firstCenter, firstRotation, firstHeight, firstRadius,
                secondCenter, Fixed64.Zero)
            || DoesCenteredFiniteConePenetrateSphere(secondCenter, secondRotation, secondHeight, secondRadius,
                firstCenter, Fixed64.Zero))
            return true;

        if (HasEqualSlopeConeSeparatingPlane(firstCenter, firstRotation, firstHeight, firstRadius,
                secondCenter, secondHeight, secondRadius, relative))
            return false;

        // If the first center is outside the second interior, a segment from
        // that center to any common interior point crosses the second boundary
        // inside the first cone. Only the second cone needs a lateral search.
        // Retain both cap tests since clipping a generator can hit the first cap.
        return DoesFiniteCapDiskEnterSolid(firstCenter, firstRotation, firstHeight, firstRadius, -1,
                secondCenter, secondRotation, secondHeight, secondRadius, true)
            || DoesFiniteCapDiskEnterSolid(secondCenter, secondRotation, secondHeight, secondRadius, -1,
                firstCenter, firstRotation, firstHeight, firstRadius, true)
            || DoesConeLateralEnterCone(firstCenter, firstRotation, firstHeight, firstRadius,
                secondBasis, secondCenter, secondHeight, secondRadius, relative);
    }

    private static bool HasEqualSlopeConeSeparatingPlane(
        Vector3d firstCenter, FixedQuaternion firstRotation, Fixed64 firstHeight, Fixed64 firstRadius,
        Vector3d secondCenter, Fixed64 secondHeight, Fixed64 secondRadius, in WideRationalBasis3d relative)
    {
        if (!WideArithmetic.SubtractSigned192(Fixed64.GetExactRawProduct(firstHeight, secondRadius),
                Fixed64.GetExactRawProduct(secondHeight, firstRadius)).IsZero)
            return false;

        // For unit apex axes A and B and c = A·B, the normals
        // R(A-B) ± sqrt(k/(1+c)) (A×B), k = H²(1-c) - R²(1+c),
        // support both cones at their facing apexes. Their axial projections
        // have magnitude R(1-c), and radial projections have length H(1-c).
        // A nonnegative gap between those support planes excludes open overlap.
        Signed192 sum = WideArithmetic.AddSigned192(relative.Denominator, relative.Yy);
        Signed192 difference = WideArithmetic.SubtractSigned192(relative.Denominator, relative.Yy);
        Signed320 radialTerm = WideArithmetic.MultiplySigned192(Fixed64.GetExactRawProduct(firstRadius, firstRadius), sum);
        Signed320 radicand = WideArithmetic.SubtractSigned320(
            WideArithmetic.MultiplySigned192(Fixed64.GetExactRawProduct(firstHeight, firstHeight), difference), radialTerm);
        if (radicand.Sign < 0)
            return false;

        WideOrientedBox.GetRelativeLocalPointNumerators(secondCenter, firstCenter, firstRotation,
            out Signed192 x, out Signed192 y, out Signed192 z, out Signed192 centerDenominator);
        Signed320 heightSum = WideArithmetic.MultiplySigned192(centerDenominator,
            WideArithmetic.AddSigned192(Signed192.Raw(firstHeight), Signed192.Raw(secondHeight)));
        Signed320 centerDot = WideArithmetic.SubtractSigned320(WideArithmetic.MultiplySigned192(y, difference),
            WideArithmetic.AddSigned320(WideArithmetic.MultiplySigned192(x, relative.Yx),
                WideArithmetic.MultiplySigned192(z, relative.Yz)));
        // The doubled apex displacement dotted with A-B and A×B shares the
        // same positive denominator. Height offsets vanish in the cross term.
        Signed320 dot = WideArithmetic.SubtractSigned320(WideArithmetic.AddSigned320(centerDot, centerDot),
            Signed320.NarrowValue(WideArithmetic.MultiplySigned320(heightSum, difference)));
        if (dot.Sign >= 0)
            return true;

        Signed320 cross = WideArithmetic.SubtractSigned320(WideArithmetic.MultiplySigned192(x, relative.Yz),
            WideArithmetic.MultiplySigned192(z, relative.Yx));
        cross = WideArithmetic.AddSigned320(cross, cross);
        // For negative dot, compare the squared terms using the complete
        // numerator products. The dots fit 266 bits and each factor 258 bits.
        Signed832 crossBound = WideArithmetic.MultiplySigned576ToSigned832(
            WideArithmetic.MultiplySigned320(cross, cross), radicand);
        Signed832 dotBound = WideArithmetic.MultiplySigned576ToSigned832(
            WideArithmetic.MultiplySigned320(dot, dot), radialTerm);
        return WideArithmetic.SubtractSigned832(crossBound, dotBound).Sign >= 0;
    }

    private static bool DoesParallelConePairPenetrate(
        Vector3d firstCenter, FixedQuaternion firstRotation, Fixed64 firstHeight, Fixed64 firstRadius,
        Vector3d secondCenter, Fixed64 secondHeight, Fixed64 secondRadius, int axisSign)
    {
        // Cross-sections share a plane and have linearly varying radii. The
        // open axial intervals must overlap. The maximum radius sum is attained
        // at an endpoint of their closure, and must strictly exceed the offset.
        WideOrientedBox.GetRelativeLocalPointNumerators(secondCenter, firstCenter, firstRotation,
            out Signed192 x, out Signed192 y, out Signed192 z, out Signed192 denominator);
        Signed192 firstExtent = Signed192.NarrowProven(WideArithmetic.MultiplySigned192(denominator, Signed192.Raw(firstHeight)));
        Signed192 secondExtent = Signed192.NarrowProven(WideArithmetic.MultiplySigned192(denominator, Signed192.Raw(secondHeight)));
        Signed192 secondOrigin = WideArithmetic.Double(y);
        Signed192 lower = WideArithmetic.Negate(firstExtent);
        Signed192 upper = firstExtent;
        Signed192 secondLower = WideArithmetic.SubtractSigned192(secondOrigin, secondExtent);
        Signed192 secondUpper = WideArithmetic.AddSigned192(secondOrigin, secondExtent);
        if (WideArithmetic.SubtractSigned192(secondLower, lower).Sign > 0)
            lower = secondLower;
        if (WideArithmetic.SubtractSigned192(secondUpper, upper).Sign < 0)
            upper = secondUpper;
        if (WideArithmetic.SubtractSigned192(upper, lower).Sign <= 0)
            return false;

        Signed320 firstScale = WideArithmetic.MultiplySigned192(Signed192.Raw(firstRadius), Signed192.Raw(secondHeight));
        Signed320 secondScale = WideArithmetic.MultiplySigned192(Signed192.Raw(secondRadius), Signed192.Raw(firstHeight));
        Signed320 relativeSlope = WideArithmetic.SubtractSigned320(secondScale, firstScale);
        Signed192 endpoint = axisSign < 0 && relativeSlope.Sign > 0 ? upper : lower;
        Signed192 secondLocal = WideArithmetic.SubtractSigned192(endpoint, secondOrigin);
        if (axisSign < 0)
            secondLocal = WideArithmetic.Negate(secondLocal);

        // All terms use denominator 2*D*heightA*heightB. With admitted rigid
        // frames, scaled coordinates and radius sum are below 2^260.
        Signed320 radiusSum = Signed320.NarrowValue(WideArithmetic.AddSigned576(
            WideArithmetic.MultiplySigned320(firstScale, WideArithmetic.SubtractSigned192(firstExtent, endpoint)),
            WideArithmetic.MultiplySigned320(secondScale, WideArithmetic.SubtractSigned192(secondExtent, secondLocal))));
        Signed320 radialScale = WideArithmetic.MultiplySigned192(
            WideArithmetic.Double(Signed192.Raw(firstHeight)), Signed192.Raw(secondHeight));
        Signed320 scaledX = Signed320.NarrowValue(WideArithmetic.MultiplySigned320(radialScale, x));
        Signed320 scaledZ = Signed320.NarrowValue(WideArithmetic.MultiplySigned320(radialScale, z));
        Signed576 distanceSquared = WideArithmetic.AddSigned576(WideArithmetic.MultiplySigned320(scaledX, scaledX),
            WideArithmetic.MultiplySigned320(scaledZ, scaledZ));
        return WideArithmetic.SubtractSigned576(WideArithmetic.MultiplySigned320(radiusSum, radiusSum), distanceSquared).Sign > 0;
    }

    private static bool DoesConeLateralEnterCone(Vector3d targetCenter, FixedQuaternion targetRotation,
        Fixed64 targetHeight, Fixed64 targetRadius, WideRationalBasis3d sourceBasis,
        Vector3d sourceCenter, Fixed64 sourceHeight, Fixed64 sourceRadius, WideRationalBasis3d relative)
    {
        // The source apex and all generator coefficients are in the target
        // frame over the same positive denominator 2*D. Scale the generator
        // parameter by 1/(1+u²) to keep the apex coordinates constant in u.
        WideOrientedBox.GetRelativeLocalPointNumerators(sourceCenter, targetCenter,
            targetRotation, out Signed192 x, out Signed192 y, out Signed192 z, out _);
        BigInteger height = sourceHeight.m_rawValue;
        BigInteger radius = sourceRadius.m_rawValue;
        BigInteger scale = ToConePairInteger(sourceBasis.Denominator) * 2;
        BigInteger targetExtent = targetHeight.m_rawValue * ToConePairInteger(relative.Denominator);
        BigInteger axisX = height * ToConePairInteger(relative.Yx);
        BigInteger axisY = height * ToConePairInteger(relative.Yy);
        BigInteger axisZ = height * ToConePairInteger(relative.Yz);
        BigInteger apexX = scale * ToConePairInteger(x) + axisX;
        BigInteger apexAxial = targetExtent - scale * ToConePairInteger(y) - axisY;
        BigInteger apexZ = scale * ToConePairInteger(z) + axisZ;
        BigInteger[] apex = { apexX, apexAxial, apexZ, 2 * targetExtent - apexAxial };
        BigInteger[] axis = { -2 * axisX, 2 * axisY, -2 * axisZ };
        BigInteger[] cosine =
        {
            2 * radius * ToConePairInteger(relative.Xx),
            -2 * radius * ToConePairInteger(relative.Xy),
            2 * radius * ToConePairInteger(relative.Xz),
        };
        BigInteger[] sine =
        {
            2 * radius * ToConePairInteger(relative.Zx),
            -2 * radius * ToConePairInteger(relative.Zy),
            2 * radius * ToConePairInteger(relative.Zz),
        };
        RemoveConeGeneratorFrameContent(new[] { apex, axis, cosine, sine });
        BigInteger shapeDivisor = BigInteger.GreatestCommonDivisor(targetHeight.m_rawValue, targetRadius.m_rawValue);
        BigInteger targetHeightRatio = targetHeight.m_rawValue / shapeDivisor;
        BigInteger targetRadiusRatio = targetRadius.m_rawValue / shapeDivisor;
        BigInteger heightSquared = targetHeightRatio * targetHeightRatio;
        BigInteger radiusSquared = targetRadiusRatio * targetRadiusRatio;
        BigInteger apexGap = heightSquared * (apex[0] * apex[0] + apex[2] * apex[2]) - radiusSquared * apex[1] * apex[1];
        if (DoesConeApexEnterCone(apex[1], apex[3], apexGap, axis[1], cosine[1], sine[1]))
            return true;

        // The two charts use u=2*w-1 for w in [0,1]. Their cosine and sine
        // numerators are (4*w-4*w², -2+4*w), both over 1+u². Negating both
        // numerators covers the other semicircle with the same denominator.
        BigInteger[] denominator = { 2, -4, 4 };
        for (int orientation = 1; orientation >= -1; orientation -= 2)
        {
            BigInteger[] gx = CreateConeGenerator(axis[0], orientation * cosine[0], orientation * sine[0]);
            BigInteger[] axial = CreateConeGenerator(axis[1], orientation * cosine[1], orientation * sine[1]);
            BigInteger[] gz = CreateConeGenerator(axis[2], orientation * cosine[2], orientation * sine[2]);
            if (DoesConeGeneratorChartEnterCone(denominator, gx, axial, gz, apex[0], apex[1], apex[2],
                    apex[3], apexGap, heightSquared, radiusSquared))
                return true;
        }
        return false;
    }

    private static BigInteger ToConePairInteger(Signed192 value) =>
        ((BigInteger)unchecked((long)value.High) << 128) + ((BigInteger)value.Middle << 64) + value.Low;

    private static bool DoesConeApexEnterCone(BigInteger apexAxial, BigInteger axialToBase,
        BigInteger apexGap, BigInteger axis, BigInteger cosine, BigInteger sine)
    {
        if (apexGap.Sign >= 0 || apexAxial.Sign <= 0 || axialToBase.Sign < 0)
            return false;
        // At the target base plane, the radial gap stays strict on a nearby
        // generator only if some direction enters the open axial interval.
        // The minimum axial slope is axis-sqrt(cosine²+sine²).
        return axialToBase.Sign > 0 || axis.Sign < 0 || cosine * cosine + sine * sine > axis * axis;
    }

    private static void RemoveConeGeneratorFrameContent(BigInteger[][] vectors)
    {
        BigInteger divisor = BigInteger.Zero;
        foreach (BigInteger[] vector in vectors)
        {
            foreach (BigInteger component in vector)
                divisor = BigInteger.GreatestCommonDivisor(divisor, component);
            if (divisor.IsOne)
                return;
        }
        // All coordinates and length bounds lose the same positive factor.
        foreach (BigInteger[] vector in vectors)
            for (int i = 0; i < vector.Length; i++)
                vector[i] /= divisor;
    }

    private static BigInteger[] CreateConeGenerator(BigInteger axis, BigInteger cosine, BigInteger sine) =>
        new[] { 2 * (axis - sine), 4 * (-axis + cosine + sine), 4 * (axis - cosine) };

    private static bool DoesConeGeneratorChartEnterCone(BigInteger[] denominator,
        BigInteger[] gx, BigInteger[] axial, BigInteger[] gz, BigInteger apexX,
        BigInteger apexAxial, BigInteger apexZ, BigInteger axialToBase, BigInteger apexGap,
        BigInteger heightSquared, BigInteger radiusSquared)
    {
        // The target gap along a generator is a*v²+2*b*v+c, with v clipped
        // to the source segment and the target axial interval. The source
        // apex and cap tests already cover negative gap at either source
        // endpoint. At a clipped target-base endpoint inside the generator,
        // the generator crosses the target cap plane, so the source spans
        // that plane. A strict radial witness then continues into the source
        // interior on the cap plane and our target cap test would find it.
        // If a source rim endpoint also lies on the target base and the source
        // lies inward, the nonparallel cap planes let the witness move inward
        // within the source disk. The source cap test would find that case.
        // The target apex plane cannot have negative gap. Thus any remaining
        // negative gap must occur at an interior vertex with a > 0.
        BigInteger[] a = new BigInteger[5];
        AddConeGeneratorProduct(a, gx, gx, heightSquared);
        AddConeGeneratorProduct(a, gz, gz, heightSquared);
        AddConeGeneratorProduct(a, axial, axial, -radiusSquared);
        BigInteger[] b = new BigInteger[3];
        AddConeGeneratorScaled(b, gx, heightSquared * apexX);
        AddConeGeneratorScaled(b, gz, heightSquared * apexZ);
        AddConeGeneratorScaled(b, axial, -radiusSquared * apexAxial);
        BigInteger[] vertexBeforeRim = new BigInteger[5];
        AddConeGeneratorScaled(vertexBeforeRim, a, 1);
        AddConeGeneratorProduct(vertexBeforeRim, b, denominator, 1);
        BigInteger[] vertexAxial = new BigInteger[5];
        AddConeGeneratorScaled(vertexAxial, a, apexAxial);
        AddConeGeneratorProduct(vertexAxial, b, axial, -1);
        BigInteger[] vertexToBase = new BigInteger[5];
        AddConeGeneratorScaled(vertexToBase, a, axialToBase);
        AddConeGeneratorProduct(vertexToBase, b, axial, 1);
        BigInteger[] vertexGap = new BigInteger[5];
        AddConeGeneratorScaled(vertexGap, a, apexGap);
        AddConeGeneratorProduct(vertexGap, b, b, -1);
        // The H² factor is common to a*c-b². On expanding the difference,
        // the pure axial terms cancel and each remaining term has at least
        // one radial factor H². The reduced coefficients fit 1,024 bits.
        for (int i = 0; i < vertexGap.Length; i++)
            vertexGap[i] /= heightSquared;

        // v=-b/a. The sign conditions keep v in (0,1/denominator), target
        // axial strictly between its caps, and the vertex gap negative.
        return HasStrictConeGeneratorParameter(new[] { a, b, vertexBeforeRim, vertexAxial, vertexToBase, vertexGap });
    }

    private static void AddConeGeneratorScaled(BigInteger[] destination, BigInteger[] source, BigInteger scale)
    {
        for (int i = 0; i < source.Length; i++)
            destination[i] += source[i] * scale;
    }

    private static void AddConeGeneratorProduct(BigInteger[] destination, BigInteger[] first,
        BigInteger[] second, BigInteger scale)
    {
        for (int i = 0; i < first.Length; i++)
            for (int j = 0; j < second.Length; j++)
                destination[i + j] += first[i] * second[j] * scale;
    }

    // With admitted rigid rotations the doubled relative-frame coordinates
    // and generator coefficients are below 2^202. Gap coefficients are below
    // 2^536. After canceling the common H² factor in the vertex gap, each
    // coefficient contains at most four coordinates and two size factors,
    // below 2^950 including the term sums.
    private const int ConeEventWords = StrictPolynomialInputWords;
    private const int ConeEventCoefficients = 5;
    private const int ConeEventPolynomialWords = ConeEventWords * ConeEventCoefficients;
    private const sbyte VaryingConeEventSign = 2;

    private static bool HasStrictConeGeneratorParameter(BigInteger[][] events)
    {
        ReadOnlySpan<sbyte> required = stackalloc sbyte[] { 1, -1, 1, 1, 1, -1 };
        Span<sbyte> constantSigns = stackalloc sbyte[required.Length];
        bool leftCellMatches = true;
        for (int i = 0; i < events.Length; i++)
        {
            BigInteger[] polynomial = events[i];
            constantSigns[i] = GetConeEventBernsteinSign(polynomial);
            if (constantSigns[i] == required[i])
                continue;
            if (constantSigns[i] != VaryingConeEventSign)
                return false;
            int first = 0;
            while (polynomial[first].IsZero)
                first++;
            leftCellMatches &= polynomial[first].Sign == required[i];
        }
        if (leftCellMatches)
            return true;

        Span<ulong> values = stackalloc ulong[required.Length * ConeEventPolynomialWords];
        Span<sbyte> valueSigns = stackalloc sbyte[required.Length * ConeEventCoefficients];
        for (int i = 0; i < events.Length; i++)
        {
            if (constantSigns[i] != VaryingConeEventSign)
                continue;
            RemoveConeEventContent(events[i]);
            WriteConeEventPolynomial(events[i], 0, values.Slice(i * ConeEventPolynomialWords, ConeEventPolynomialWords),
                valueSigns.Slice(i * ConeEventCoefficients, ConeEventCoefficients));
        }

        // Tangency creates an even-multiplicity vertex gap root. The cheap
        // strict polynomial check rejects it without materializing any roots.
        if (constantSigns[^1] == VaryingConeEventSign
            && !HasNegativeFiniteAxisPolynomial(values[^ConeEventPolynomialWords..], valueSigns[^ConeEventCoefficients..]))
        {
            return false;
        }

        // Each open sign cell starts at zero or immediately right of an event
        // root inside the chart. The two charts meet at their endpoints, where
        // a strict witness also occurs in a neighboring open cell.
        // Start with the gap roots, which bound the cells that can penetrate.
        for (int i = events.Length - 1; i >= 0; i--)
        {
            if (constantSigns[i] == VaryingConeEventSign
                && DoesConeEventRightCellPenetrate(events, i, values, valueSigns, constantSigns, required))
                return true;
        }
        return false;
    }

    private static sbyte GetConeEventBernsteinSign(BigInteger[] polynomial)
    {
        // The quartic Bernstein basis is positive throughout (0,1). A
        // weakly one-signed row therefore supplies a constant open-cell sign.
        BigInteger a = 12 * polynomial[0];
        BigInteger b = polynomial[1];
        BigInteger c = polynomial[2];
        BigInteger d = polynomial.Length == 5 ? polynomial[3] : BigInteger.Zero;
        BigInteger e = polynomial.Length == 5 ? polynomial[4] : BigInteger.Zero;
        BigInteger second = a + 3 * b;
        BigInteger third = a + 6 * b + 2 * c;
        BigInteger fourth = a + 9 * b + 6 * c + 3 * d;
        BigInteger fifth = a + 12 * (b + c + d + e);
        int signs = (1 << (a.Sign + 1)) | (1 << (second.Sign + 1)) | (1 << (third.Sign + 1))
            | (1 << (fourth.Sign + 1)) | (1 << (fifth.Sign + 1));
        return (signs & 5) switch
        {
            1 => -1,
            4 => 1,
            5 => VaryingConeEventSign,
            _ => 0,
        };
    }

    private static void RemoveConeEventContent(BigInteger[] polynomial)
    {
        BigInteger divisor = BigInteger.Zero;
        foreach (BigInteger coefficient in polynomial)
            divisor = BigInteger.GreatestCommonDivisor(divisor, coefficient);
        // Only varying, and therefore nonzero, event polynomials reach here.
        for (int i = 0; i < polynomial.Length; i++)
            polynomial[i] /= divisor;
    }

    private static void WriteConeEventPolynomial(BigInteger[] polynomial, int derivative,
        Span<ulong> values, Span<sbyte> signs)
    {
        values.Clear();
        signs.Clear();
        Span<byte> bytes = stackalloc byte[ConeEventWords * sizeof(ulong)];
        for (int i = derivative; i < polynomial.Length; i++)
        {
            BigInteger coefficient = polynomial[i];
            for (int order = 0; order < derivative; order++)
                coefficient *= i - order;
            if (coefficient.IsZero)
                continue;
            int slot = i - derivative;
            signs[slot] = (sbyte)coefficient.Sign;
            bytes.Clear();
            bool written = BigInteger.Abs(coefficient).TryWriteBytes(bytes, out int count, isUnsigned: true);
            Debug.Assert(written);
            int words = (count + sizeof(ulong) - 1) / sizeof(ulong);
            for (int word = 0; word < words; word++)
                values[slot * ConeEventWords + word] = BinaryPrimitives.ReadUInt64LittleEndian(bytes[(word * sizeof(ulong))..]);
        }
    }

    private static bool DoesConeEventRightCellPenetrate(BigInteger[][] events, int eventIndex,
        ReadOnlySpan<ulong> values, ReadOnlySpan<sbyte> valueSigns, ReadOnlySpan<sbyte> constantSigns,
        ReadOnlySpan<sbyte> required)
    {
        ReadOnlySpan<ulong> definingValues = values.Slice(eventIndex * ConeEventPolynomialWords, ConeEventPolynomialWords);
        ReadOnlySpan<sbyte> definingSigns = valueSigns.Slice(eventIndex * ConeEventCoefficients, ConeEventCoefficients);
        Span<ulong> compact = stackalloc ulong[8 * 8];
        Span<int> shifts = stackalloc int[8];
        FiniteAxisValueRoots roots = GetFiniteValueRoots(definingValues, definingSigns, compact, shifts);
        if (roots.Count == 0)
            return false;
        Span<ulong> cell = stackalloc ulong[GetFiniteValueRootCellWords(definingValues, definingSigns)];
        ReadOnlySpan<ulong> rightEndpoint = stackalloc ulong[] { 1 };
        for (int ordinal = 0; ordinal < roots.Count; ordinal++)
        {
            FiniteAxisValueRoot root = FiniteAxisValueRoots.GetRoot(roots, ordinal, definingValues, definingSigns, cell);
            // A constant Bernstein sign is only certified inside this chart.
            if (CompareFiniteValueRootToDyadic(root, rightEndpoint, 0) == 0)
                break;
            bool matches = true;
            for (int i = events.Length - 1; i >= 0; i--)
            {
                if (constantSigns[i] != VaryingConeEventSign)
                    continue;
                int sign = i == eventIndex ? 0 : GetSignAtFiniteValueRootAndRefine(ref root,
                    values.Slice(i * ConeEventPolynomialWords, ConeEventPolynomialWords),
                    valueSigns.Slice(i * ConeEventCoefficients, ConeEventCoefficients));
                if (sign == 0)
                    sign = GetConeEventDerivativeSign(ref root, events[i]);
                if (sign == required[i])
                    continue;
                matches = false;
                break;
            }
            if (matches)
                return true;
        }
        return false;
    }

    private static int GetConeEventDerivativeSign(scoped ref FiniteAxisValueRoot root, BigInteger[] polynomial)
    {
        Span<ulong> values = stackalloc ulong[ConeEventPolynomialWords];
        Span<sbyte> signs = stackalloc sbyte[ConeEventCoefficients];
        // Every queried event is nonzero. Its leading derivative is constant
        // and nonzero, so a right-limit sign must be found.
        int derivative = 0;
        int sign;
        do
        {
            WriteConeEventPolynomial(polynomial, ++derivative, values, signs);
            sign = GetSignAtFiniteValueRootAndRefine(ref root, values, signs);
        }
        while (sign == 0);
        return sign;
    }
}
