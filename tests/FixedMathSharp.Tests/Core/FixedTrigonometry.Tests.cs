using System;
using System.Numerics;
using Xunit;

namespace FixedMathSharp.Tests;

public class FixedTrigonometryTests
{
    #region Test: Pow Method

    [Fact]
    public void Pow_RaisesValueToPositiveExponent()
    {
        var baseValue = new Fixed64(2);
        var exponent = new Fixed64(3);
        var result = FixedMath.Pow(baseValue, exponent);
        Assert.Equal(new Fixed64(8), result); // 2^3 = 8
    }

    [Fact]
    public void Pow_RaisesValueToZeroExponent_ReturnsOne()
    {
        var baseValue = new Fixed64(5);
        var exponent = Fixed64.Zero;
        var result = FixedMath.Pow(baseValue, exponent);
        Assert.Equal(Fixed64.One, result); // Any number raised to 0 is 1
    }

    [Fact]
    public void Pow_RaisesToNegativeExponent()
    {
        var baseValue = new Fixed64(2);
        var exponent = new Fixed64(-1);
        var result = FixedMath.Pow(baseValue, exponent);
        Assert.Equal(Fixed64.FromDouble(0.5), result); // 2^-1 = 0.5
    }

    [Fact]
    public void Pow_ZeroToNegativeExponent_ThrowsException()
    {
        var baseValue = Fixed64.Zero;
        var exponent = new Fixed64(-1);
        Assert.Throws<DivideByZeroException>(() => FixedMath.Pow(baseValue, exponent));
    }

    [Fact]
    public void Pow_OneBase_ReturnsOneForAnyExponent()
    {
        var result = FixedMath.Pow(Fixed64.One, Fixed64.FromDouble(7.5));
        Assert.Equal(Fixed64.One, result);
    }

    [Fact]
    public void Pow_ZeroBaseWithPositiveExponent_ReturnsZero()
    {
        var result = FixedMath.Pow(Fixed64.Zero, new Fixed64(3));
        Assert.Equal(Fixed64.Zero, result);
    }

    [Fact]
    public void Pow_MatchesReferenceAcrossFractionalExponents()
    {
        var values = new (double Base, double Exponent)[]
        {
            (0.25d, -0.5d),
            (0.5d, 0.5d),
            (1.5d, 1.25d),
            (2.0d, -2.0d),
            (3.0d, 0.75d),
            (8.0d, 0.333333333d)
        };

        foreach ((double baseValue, double exponent) in values)
        {
            var expected = Fixed64.FromDouble(Math.Pow(baseValue, exponent));

            FixedMathTestHelper.AssertWithinRelativeTolerance(
                expected,
                FixedMath.Pow(Fixed64.FromDouble(baseValue), Fixed64.FromDouble(exponent)),
                Fixed64.FromDouble(0.001),
                $"pow({baseValue}, {exponent}) exceeded tolerance.");
        }
    }

    #endregion

    #region Test: Pow2 Method

    [Fact]
    public void Pow2_ZeroExponent_ReturnsOne()
    {
        var result = FixedMath.Pow2(Fixed64.Zero);
        Assert.Equal(Fixed64.One, result);
    }

    [Fact]
    public void Pow2_PositiveAndNegativeOne_ReturnExpectedPowers()
    {
        Assert.Equal(Fixed64.Two, FixedMath.Pow2(Fixed64.One));
        Assert.Equal(Fixed64.Half, FixedMath.Pow2(-Fixed64.One));
    }

    [Fact]
    public void Pow2_FractionalNegativeExponent_UsesReciprocalPath()
    {
        var exponent = Fixed64.FromDouble(-2.5);
        var expected = Fixed64.FromDouble(Math.Pow(2d, -2.5));
        var result = FixedMath.Pow2(exponent);

        FixedMathTestHelper.AssertWithinRelativeTolerance(expected, result);
    }

    [Fact]
    public void Pow2_LargeMagnitudes_Saturate()
    {
        Assert.Equal(Fixed64.MaxValue, FixedMath.Pow2(Fixed64.Log2Max));
        Assert.Equal(Fixed64.MinIncrement, FixedMath.Pow2(-Fixed64.Log2Max));
    }

    [Fact]
    public void Pow2_ExponentAtRepresentableOverflow_Saturates()
    {
        Assert.Equal(Fixed64.MaxValue, FixedMath.Pow2(new Fixed64(31)));
    }

    [Fact]
    public void Pow2_LargestFractionalExponentBelowOverflow_ReturnsFiniteValue()
    {
        var exponent = Fixed64.FromRaw((30L << FixedMath.SHIFT_AMOUNT_I) | FixedMath.MAX_SHIFTED_AMOUNT_UI);

        Assert.True(FixedMath.Pow2(exponent) < Fixed64.MaxValue);
    }

    [Fact]
    public void GetHypotenuse_ReturnsPythagoreanLength()
    {
        Assert.Equal(new Fixed64(5), FixedMath.GetHypotenuse(new Fixed64(3), new Fixed64(4)));
    }

    [Fact]
    public void GetHypotenuse_WhenSquaresSaturate_ReturnsRepresentableLength()
    {
        Assert.Equal(new Fixed64(100000), FixedMath.GetHypotenuse(new Fixed64(-60000), new Fixed64(80000)));
        Assert.Equal(Fixed64.MaxValue, FixedMath.GetHypotenuse(Fixed64.MaxValue, Fixed64.MaxValue));
    }

    [Fact]
    public void Pow2_MatchesReferenceAcrossSafeRange()
    {
        var exponents = new[]
        {
            -8.0d,
            -4.0d,
            -2.0d,
            -0.5d,
            0.5d,
            1.5d,
            4.0d,
            8.0d,
            16.0d
        };

        foreach (double exponent in exponents)
        {
            var expected = Fixed64.FromDouble(Math.Pow(2d, exponent));

            FixedMathTestHelper.AssertWithinRelativeTolerance(
                expected,
                FixedMath.Pow2(Fixed64.FromDouble(exponent)),
                Fixed64.FromDouble(0.001),
                $"pow2({exponent}) exceeded tolerance.");
        }
    }

    #endregion

    #region Test: Sqrt Method

    [Fact]
    public void Sqrt_PositiveValue_ReturnsSquareRoot()
    {
        var value = new Fixed64(4);
        var result = FixedMath.Sqrt(value);
        Assert.Equal(new Fixed64(2), result); // sqrt(4) = 2
    }

    [Fact]
    public void Sqrt_NegativeValue_ThrowsException()
    {
        var value = new Fixed64(-4);
        Assert.Throws<ArgumentOutOfRangeException>(() => FixedMath.Sqrt(value));
    }

    [Fact]
    public void Sqrt_TinyRawValue_RemainsRepresentable()
    {
        var result = FixedMath.Sqrt(Fixed64.MinIncrement);

        Assert.True(result > Fixed64.Zero);
        FixedMathTestHelper.AssertWithinRelativeTolerance(
            Fixed64.FromDouble(Math.Sqrt((double)Fixed64.MinIncrement)),
            result,
            Fixed64.FromDouble(0.001));
    }

    [Fact]
    public void Sqrt_Zero_ReturnsZero()
    {
        var value = Fixed64.Zero;
        var result = FixedMath.Sqrt(value);
        Assert.Equal(Fixed64.Zero, result);
    }

    [Fact]
    public void Sqrt_NonPerfectSquare_ReturnsApproximateSquareRoot()
    {
        var value = new Fixed64(2);
        var result = FixedMath.Sqrt(value);
        var expected = Fixed64.FromDouble(Math.Sqrt(2d));

        FixedMathTestHelper.AssertWithinRelativeTolerance(expected, result);
    }

    [Fact]
    public void Sqrt_FractionalInputs_MatchReference()
    {
        var values = new[] { 0.0625d, 0.125d, 0.25d, 0.5d, 0.75d, 1.5d, 3.75d };

        foreach (double value in values)
        {
            var expected = Fixed64.FromDouble(Math.Sqrt(value));
            var result = FixedMath.Sqrt(Fixed64.FromDouble(value));

            FixedMathTestHelper.AssertWithinRelativeTolerance(
                expected,
                result,
                Fixed64.FromDouble(0.001),
                $"sqrt({value}) exceeded tolerance.");
        }
    }

    [Fact]
    public void Sqrt_PerfectSquares_ReturnExactRoots()
    {
        for (int root = 1; root <= 128; root++)
        {
            var value = new Fixed64(root * root);
            Assert.Equal(new Fixed64(root), FixedMath.Sqrt(value));
        }
    }

    [Theory]
    [InlineData(3L, 113_511L)] // Below the fixed-point rounding threshold.
    [InlineData(2_147_483_647L, 3_037_000_499L)]
    [InlineData(2_147_483_648L, 3_037_000_500L)]
    [InlineData(2_147_483_649L, 3_037_000_500L)]
    [InlineData(4_294_967_295L, 4_294_967_295L)]
    [InlineData(4_294_967_296L, 4_294_967_296L)]
    [InlineData(4_295_098_368L, 4_295_032_831L)] // One below 65537 squared.
    [InlineData(17_179_869_187L, 8_589_934_592L)] // Exactly on the rounding threshold.
    [InlineData(17_179_869_188L, 8_589_934_593L)]
    [InlineData(4_611_686_022_722_355_199L, 140_737_488_420_864L)]
    [InlineData(4_611_686_022_722_355_200L, 140_737_488_420_864L)]
    [InlineData(5_290_000_004_295_285_798L, 150_732_800_061_194L)] // Large remainder affects the last bit.
    [InlineData(long.MaxValue, 199_032_864_766_430L)]
    public void Sqrt_RawBoundaries_PreserveExactRounding(long raw, long expected)
    {
        Assert.Equal(Fixed64.FromRaw(expected), FixedMath.Sqrt(Fixed64.FromRaw(raw)));
    }

    [Fact]
    public void Sqrt_LargeRawValue_UsesLargeRemainderPath()
    {
        var value = Fixed64.FromRaw(7610643186905657857L);
        var result = FixedMath.Sqrt(value);
        var expected = Fixed64.FromDouble(Math.Sqrt((double)value));

        FixedMathTestHelper.AssertWithinRelativeTolerance(expected, result, Fixed64.FromDouble(0.001));
    }

    [Fact]
    public void Sqrt_MaxValue_RemainsInRange()
    {
        var result = FixedMath.Sqrt(Fixed64.MaxValue);
        var expected = Fixed64.FromDouble(Math.Sqrt((double)Fixed64.MaxValue));

        FixedMathTestHelper.AssertWithinRelativeTolerance(expected, result, Fixed64.FromDouble(0.001));
        FixedMathTestHelper.AssertWithinRange(result, Fixed64.Zero, Fixed64.MaxValue);
    }

    #endregion

    #region Test: Log2 and Ln Methods

    [Fact]
    public void Value_ReturnsCorrectLog()
    {
        var value = new Fixed64(8);
        var result = FixedMath.Log2(value);
        Assert.Equal(new Fixed64(3), result); // log2(8) = 3
    }

    [Fact]
    public void Log2_Zero_ThrowsException()
    {
        var value = Fixed64.Zero;
        Assert.Throws<ArgumentOutOfRangeException>(() => FixedMath.Log2(value));
    }

    [Fact]
    public void Log2_Fraction_ReturnsNegativePower()
    {
        var result = FixedMath.Log2(Fixed64.Half);
        Assert.Equal(-Fixed64.One, result);
    }

    [Fact]
    public void Log2_PowersOfTwo_ReturnExactExponents()
    {
        for (int exponent = -8; exponent <= 16; exponent++)
        {
            var value = FixedMath.Pow2(new Fixed64(exponent));
            Assert.Equal(new Fixed64(exponent), FixedMath.Log2(value));
        }
    }

    [Fact]
    public void Ln_PositiveValue_ReturnsCorrectLog()
    {
        var value = Fixed64.FromDouble(Math.E);
        var result = FixedMath.Ln(value);
        FixedMathTestHelper.AssertWithinRelativeTolerance(Fixed64.One, result); // ln(e) = 1
    }

    [Fact]
    public void Ln_NegativeValue_ThrowsException()
    {
        var value = Fixed64.FromDouble(-1);
        Assert.Throws<ArgumentOutOfRangeException>(() => FixedMath.Ln(value));
    }

    [Fact]
    public void Log2AndLn_MatchReferenceAcrossPositiveRange()
    {
        var values = new[] { 0.125d, 0.25d, 0.5d, 1.5d, 2.0d, 3.75d, 16.0d, 31.5d };

        foreach (double value in values)
        {
            var input = Fixed64.FromDouble(value);

            FixedMathTestHelper.AssertWithinRelativeTolerance(
                Fixed64.FromDouble(Math.Log2(value)),
                FixedMath.Log2(input),
                Fixed64.FromDouble(0.001),
                $"log2({value}) exceeded tolerance.");

            FixedMathTestHelper.AssertWithinRelativeTolerance(
                Fixed64.FromDouble(Math.Log(value)),
                FixedMath.Ln(input),
                Fixed64.FromDouble(0.001),
                $"ln({value}) exceeded tolerance.");
        }
    }

    #endregion

    #region Test: Rad2Deg and Deg2Rad Methods

    [Fact]
    public void Rad2Deg_ConvertsRadiansToDegrees()
    {
        var radians = Fixed64.HalfPi; // π/2 radians
        var result = FixedMath.RadToDeg(radians);
        var expected = new Fixed64(90);
        FixedMathTestHelper.AssertWithinRelativeTolerance(expected, result);
    }

    [Fact]
    public void Deg2Rad_ConvertsDegreesToRadians()
    {
        var degrees = (Fixed64)180;
        var result = FixedMath.DegToRad(degrees);
        var expected = Fixed64.Pi; // 180 degrees = π radians
        FixedMathTestHelper.AssertWithinRelativeTolerance(expected, result);
    }

    [Fact]
    public void DegToRad_MatchesFullDomainBigIntegerOracle()
    {
        long evenMidpointRaw = 48_318_382_080L;
        long oddMidpointRaw = 144_955_146_240L;
        AssertExactHalfRemainder(
            evenMidpointRaw,
            Fixed64.Pi.m_rawValue,
            Fixed64.OneEighty.m_rawValue,
            expectedLowerQuotientEven: true);
        AssertExactHalfRemainder(
            oddMidpointRaw,
            Fixed64.Pi.m_rawValue,
            Fixed64.OneEighty.m_rawValue,
            expectedLowerQuotientEven: false);

        long[] degreeRawValues =
        {
            0L,
            Fixed64.OneEighty.m_rawValue,
            -Fixed64.OneEighty.m_rawValue,
            evenMidpointRaw - 1L,
            evenMidpointRaw,
            evenMidpointRaw + 1L,
            oddMidpointRaw - 1L,
            oddMidpointRaw,
            oddMidpointRaw + 1L,
            new Fixed64(1_000_000).m_rawValue,
            long.MinValue,
            long.MaxValue,
        };

        foreach (long degreeRaw in degreeRawValues)
        {
            Fixed64 expected = MultiplyDivideOracle(
                degreeRaw,
                Fixed64.Pi.m_rawValue,
                Fixed64.OneEighty.m_rawValue);

            Assert.Equal(expected, FixedMath.DegToRad(Fixed64.FromRaw(degreeRaw)));
        }
    }

    [Fact]
    public void RadToDeg_MatchesFullDomainBigIntegerOracleAndSaturatesOnlyFinalOverflow()
    {
        long closestBelowHalfRaw = 562_694_588L;
        long closestAboveHalfRaw = 1_123_935_125L;
        AssertClosestHalfRemainder(
            closestBelowHalfRaw,
            Fixed64.OneEighty.m_rawValue,
            Fixed64.Pi.m_rawValue,
            expectedAboveHalf: false);
        AssertClosestHalfRemainder(
            closestAboveHalfRaw,
            Fixed64.OneEighty.m_rawValue,
            Fixed64.Pi.m_rawValue,
            expectedAboveHalf: true);

        long[] radianRawValues =
        {
            0L,
            Fixed64.Pi.m_rawValue,
            -Fixed64.Pi.m_rawValue,
            closestBelowHalfRaw - 1L,
            closestBelowHalfRaw,
            closestBelowHalfRaw + 1L,
            closestAboveHalfRaw,
            new Fixed64(20_000_000).m_rawValue,
            new Fixed64(-20_000_000).m_rawValue,
            long.MinValue,
            long.MaxValue,
        };

        foreach (long radianRaw in radianRawValues)
        {
            Fixed64 expected = MultiplyDivideOracle(
                radianRaw,
                Fixed64.OneEighty.m_rawValue,
                Fixed64.Pi.m_rawValue);

            Assert.Equal(expected, FixedMath.RadToDeg(Fixed64.FromRaw(radianRaw)));
        }
    }

    #endregion

    #region Test: Sin and Cos Methods

    [Fact]
    public void Sin_ReturnsSineOfAngle()
    {
        var angle = Fixed64.HalfPi; // π/2 radians = 90 degrees
        var result = FixedMath.Sin(angle);
        Assert.Equal(Fixed64.One, result); // sin(90°) = 1
    }

    [Fact]
    public void Cos_ReturnsCosineOfAngle()
    {
        var angle = Fixed64.Pi; // π radians = 180 degrees
        var result = FixedMath.Cos(angle);
        Assert.Equal(-Fixed64.One, result); // cos(180°) = -1
    }

    [Fact]
    public void Cos_NegativePiOver2_ReturnsZero()
    {
        var result = FixedMath.Cos(-Fixed64.HalfPi);
        Assert.Equal(Fixed64.Zero, result);
    }

    [Fact]
    public void Sin_HandlesSpecialCasesExactly()
    {
        Assert.Equal(-Fixed64.One, FixedMath.Sin(-Fixed64.HalfPi));
        Assert.Equal(Fixed64.Zero, FixedMath.Sin(Fixed64.Pi));
        Assert.Equal(Fixed64.Zero, FixedMath.Sin(-Fixed64.Pi));
        Assert.Equal(Fixed64.Zero, FixedMath.Sin(Fixed64.TwoPi));
        Assert.Equal(Fixed64.Zero, FixedMath.Sin(-Fixed64.TwoPi));
    }

    [Fact]
    public void SinAndCos_NearQuadrantBoundaries_ShouldRemainContinuousWithinDefaultTolerance()
    {
        Fixed64 offset = Fixed64.MinIncrement;

        AssertNear(Fixed64.One, FixedMath.Sin(Fixed64.HalfPi - offset));
        AssertNear(Fixed64.One, FixedMath.Sin(Fixed64.HalfPi + offset));
        AssertNear(-Fixed64.One, FixedMath.Sin(-Fixed64.HalfPi - offset));
        AssertNear(-Fixed64.One, FixedMath.Sin(-Fixed64.HalfPi + offset));
        AssertNear(Fixed64.One, FixedMath.Cos(-offset));
        AssertNear(Fixed64.One, FixedMath.Cos(offset));

        static void AssertNear(Fixed64 expected, Fixed64 actual)
        {
            Fixed64 error = (expected - actual).Abs();
            Assert.True(
                error <= Fixed64.Epsilon,
                $"Expected {actual} to be within {Fixed64.Epsilon} of {expected}; error was {error} ({error.m_rawValue} raw).");
        }
    }

    [Fact]
    public void SinAndCos_SampledPrincipalRange_ShouldStayWithinPublishedErrorBound()
    {
        Fixed64 tolerance = FixedMath.CanonicalSinCosErrorBound;
        Fixed64 maxSinError = Fixed64.Zero;
        Fixed64 maxCosError = Fixed64.Zero;
        Fixed64 maxSinAngle = Fixed64.Zero;
        Fixed64 maxCosAngle = Fixed64.Zero;

        for (int halfDegrees = -360; halfDegrees <= 360; halfDegrees++)
        {
            Fixed64 angle = FixedMath.DegToRad(Fixed64.FromFraction(halfDegrees, 2));
            double angleDouble = Fixed64.ToDouble(angle.m_rawValue);
            Fixed64 sinError = (Fixed64.FromDouble(Math.Sin(angleDouble)) - FixedMath.Sin(angle)).Abs();
            Fixed64 cosError = (Fixed64.FromDouble(Math.Cos(angleDouble)) - FixedMath.Cos(angle)).Abs();
            if (sinError > maxSinError)
            {
                maxSinError = sinError;
                maxSinAngle = angle;
            }

            if (cosError > maxCosError)
            {
                maxCosError = cosError;
                maxCosAngle = angle;
            }
        }

        Assert.True(
            maxSinError <= tolerance,
            $"Maximum sine error {maxSinError} at {maxSinAngle} exceeded {tolerance}.");
        Assert.True(
            maxCosError <= tolerance,
            $"Maximum cosine error {maxCosError} at {maxCosAngle} exceeded {tolerance}.");
    }

    [Fact]
    public void SinAndCos_RawNeighborhoodsAroundReductionSeams_ShouldStayWithinPublishedErrorBound()
    {
        Fixed64[] seams =
        {
            -Fixed64.TwoPi,
            -Fixed64.Pi,
            -Fixed64.HalfPi,
            -Fixed64.PiOver4,
            Fixed64.Zero,
            Fixed64.PiOver4,
            Fixed64.HalfPi,
            Fixed64.Pi,
            Fixed64.TwoPi
        };

        foreach (Fixed64 seam in seams)
        {
            Fixed64 tolerance = FixedMath.CanonicalSinCosErrorBound;
            if (seam.Abs() == Fixed64.TwoPi)
            {
                Fixed64 singleTurnPhaseError = (
                    Fixed64.FromDouble(Math.PI * 2)
                    - Fixed64.TwoPi).Abs();
                tolerance += singleTurnPhaseError;
            }

            for (long rawOffset = -1_024; rawOffset <= 1_024; rawOffset++)
            {
                Fixed64 angle = Fixed64.FromRaw(seam.m_rawValue + rawOffset);
                double angleDouble = Fixed64.ToDouble(angle.m_rawValue);
                Fixed64 expectedSin = Fixed64.FromDouble(Math.Sin(angleDouble));
                Fixed64 expectedCos = Fixed64.FromDouble(Math.Cos(angleDouble));
                Fixed64 sinError = (expectedSin - FixedMath.Sin(angle)).Abs();
                Fixed64 cosError = (expectedCos - FixedMath.Cos(angle)).Abs();

                Assert.True(
                    sinError <= tolerance,
                    $"Sine error {sinError.m_rawValue} raw exceeded {tolerance.m_rawValue} raw at {angle.m_rawValue} raw.");
                Assert.True(
                    cosError <= tolerance,
                    $"Cosine error {cosError.m_rawValue} raw exceeded {tolerance.m_rawValue} raw at {angle.m_rawValue} raw.");
            }
        }
    }

    [Fact]
    public void Sin_NormalizesAnglesOutsidePrincipalRange()
    {
        var positiveAngle = Fixed64.Pi + Fixed64.PiOver4;
        var negativeAngle = -positiveAngle;
        var expectedPositive = -FixedMath.Sqrt(Fixed64.Half);
        var expectedNegative = FixedMath.Sqrt(Fixed64.Half);

        FixedMathTestHelper.AssertWithinRelativeTolerance(expectedPositive, FixedMath.Sin(positiveAngle));
        FixedMathTestHelper.AssertWithinRelativeTolerance(expectedNegative, FixedMath.Sin(negativeAngle));
    }

    #endregion

    #region Test: Tan Method

    [Fact]
    public void Tan_ReturnsTangentOfAngle()
    {
        var angle = new Fixed64(45); // 45 degrees in radians
        var result = FixedMath.Tan(FixedMath.DegToRad(angle));
        var expected = Fixed64.One; // tan(45°) ≈ 1.0
        FixedMathTestHelper.AssertWithinRelativeTolerance(expected, result);
    }

    [Fact]
    public void Tan_HandlesSpecialCasesExactly()
    {
        Assert.Equal(Fixed64.Zero, FixedMath.Tan(Fixed64.Zero));
        Assert.Equal(-Fixed64.One, FixedMath.Tan(-Fixed64.PiOver4));
    }

    [Fact]
    public void Tan_NormalizesAnglesOutsideHalfPiRange()
    {
        FixedMathTestHelper.AssertWithinRelativeTolerance(-Fixed64.One, FixedMath.Tan(3 * Fixed64.PiOver4));
        FixedMathTestHelper.AssertWithinRelativeTolerance(Fixed64.One, FixedMath.Tan(-3 * Fixed64.PiOver4));
    }

    [Fact]
    public void Tan_TinyRawValue_RemainsNearIdentity()
    {
        var value = Fixed64.FromRaw(1);
        var result = FixedMath.Tan(value);

        Assert.Equal(value, result);
    }

    [Fact]
    public void Tan_MatchesReferenceAcrossPrincipalRange()
    {
        var values = new[]
        {
            -1.25d,
            -1.0d,
            -0.75d,
            -0.5d,
            -0.25d,
            0.25d,
            0.5d,
            0.75d,
            1.0d,
            1.25d
        };

        foreach (double value in values)
        {
            var angle = Fixed64.FromDouble(value);
            var expected = Fixed64.FromDouble(Math.Tan(value));

            FixedMathTestHelper.AssertWithinRelativeTolerance(
                expected,
                FixedMath.Tan(angle),
                Fixed64.FromDouble(0.0005),
                $"tan({value}) exceeded tolerance.");
        }
    }

    #endregion

    #region Test: Asin Method

    [Fact]
    public void Asin_ReturnsArcsine()
    {
        var value = Fixed64.One; // sin(90°) = 1
        var result = FixedMath.Asin(value);
        Assert.Equal(Fixed64.HalfPi, result); // asin(1) = π/2
    }

    [Fact]
    public void Asin_ValidInput_DoesNotAllocate()
    {
        var value = Fixed64.Zero;
        var expected = Fixed64.Zero;

        _ = FixedMath.Asin(value);

        long before = GC.GetAllocatedBytesForCurrentThread();
        var result = FixedMath.Asin(value);
        long allocated = GC.GetAllocatedBytesForCurrentThread() - before;

        Assert.Equal(expected, result);
        Assert.Equal(0, allocated);
    }

    [Fact]
    public void Asin_ReturnsNegativePiOver2()
    {
        var value = -Fixed64.One; // sin(-90°) = -1
        var result = FixedMath.Asin(value);
        Assert.Equal(-Fixed64.HalfPi, result); // asin(-1) = -π/2
    }

    [Fact]
    public void Asin_ReturnsAsinOfHalf()
    {
        var value = Fixed64.FromDouble(0.5);
        var result = FixedMath.Asin(value);
        var expected = Fixed64.PiOver6;  // asin(0.5) ≈ π/6 ≈ 0.5236 radians
        FixedMathTestHelper.AssertWithinRelativeTolerance(expected, result);
    }

    [Fact]
    public void Asin_ReturnsAsinOfNegativeHalf()
    {
        var value = Fixed64.FromDouble(-0.5);
        var result = FixedMath.Asin(value);
        var expected = -Fixed64.PiOver6;  // asin(-0.5) ≈ -π/6 ≈ -0.5236 radians
        FixedMathTestHelper.AssertWithinRelativeTolerance(expected, result);
    }

    [Fact]
    public void Asin_ThrowsForOutOfDomain()
    {
        var value = new Fixed64(2); // Value greater than 1
        Assert.Throws<ArithmeticException>(() => FixedMath.Asin(value));
    }

    [Fact]
    public void Asin_ThrowsForLessThanNegativeOne()
    {
        var value = new Fixed64(-2);
        Assert.Throws<ArithmeticException>(() => FixedMath.Asin(value));
    }

    [Fact]
    public void Asin_ReturnsZeroForZero()
    {
        var value = Fixed64.Zero;
        var result = FixedMath.Asin(value);
        Assert.Equal(Fixed64.Zero, result); // asin(0) = 0
    }

    [Fact]
    public void Asin_UsesPadeApproximationForSmallValues()
    {
        var value = Fixed64.FromDouble(0.25);
        var result = FixedMath.Asin(value);
        var expected = Fixed64.FromDouble(Math.Asin(0.25d));

        FixedMathTestHelper.AssertWithinRelativeTolerance(expected, result, Fixed64.FromDouble(0.001));
    }

    [Fact]
    public void Asin_UsesAcosIdentityForLargeMagnitudes()
    {
        var positive = Fixed64.FromDouble(0.75);
        var negative = Fixed64.FromDouble(-0.75);

        FixedMathTestHelper.AssertWithinRelativeTolerance(Fixed64.FromDouble(Math.Asin(0.75d)), FixedMath.Asin(positive));
        FixedMathTestHelper.AssertWithinRelativeTolerance(Fixed64.FromDouble(Math.Asin(-0.75d)), FixedMath.Asin(negative));
    }

    #endregion

    #region Test: Acos Method

    [Fact]
    public void Acos_ReturnsArccosine()
    {
        var value = Fixed64.Zero; // cos(90°) = 0
        var result = FixedMath.Acos(value);
        Assert.Equal(Fixed64.HalfPi, result); // acos(0) = π/2
    }

    [Fact]
    public void Acos_ValidInput_DoesNotAllocate()
    {
        var value = Fixed64.Zero;
        var expected = Fixed64.HalfPi;

        _ = FixedMath.Acos(value);

        long before = GC.GetAllocatedBytesForCurrentThread();
        var result = FixedMath.Acos(value);
        long allocated = GC.GetAllocatedBytesForCurrentThread() - before;

        Assert.Equal(expected, result);
        Assert.Equal(0, allocated);
    }

    [Fact]
    public void Acos_ReturnsZeroForOne()
    {
        var value = Fixed64.One; // cos(0°) = 1
        var result = FixedMath.Acos(value);
        Assert.Equal(Fixed64.Zero, result); // acos(1) = 0
    }

    [Fact]
    public void Acos_ReturnsPiForNegativeOne()
    {
        var value = -Fixed64.One; // cos(180°) = -1
        var result = FixedMath.Acos(value);
        Assert.Equal(Fixed64.Pi, result); // acos(-1) = π
    }

    [Fact]
    public void Acos_ReturnsPiOver3ForHalf()
    {
        var value = Fixed64.FromDouble(0.5); // cos(60°) = 0.5
        var result = FixedMath.Acos(value);
        var expected = Fixed64.PiOver3; // acos(0.5) ≈ π/3 ≈ 1.0472 radians
        FixedMathTestHelper.AssertWithinRelativeTolerance(expected, result);
    }

    [Fact]
    public void Acos_Returns2PiOver3ForNegativeHalf()
    {
        var value = Fixed64.FromDouble(-0.5); // cos(120°) = -0.5
        var result = FixedMath.Acos(value);
        var expected = Fixed64.TwoPi / 3; // acos(-0.5) ≈ 2π/3 ≈ 2.0944 radians
        FixedMathTestHelper.AssertWithinRelativeTolerance(expected, result);
    }

    [Fact]
    public void Acos_ThrowsOutOfRangeForGreaterThanOne()
    {
        var value = Fixed64.FromDouble(1.1);
        Assert.Throws<ArithmeticException>(() => FixedMath.Acos(value));
    }

    [Fact]
    public void Acos_ThrowsOutOfRangeForLessThanNegativeOne()
    {
        var value = Fixed64.FromDouble(-1.1);
        Assert.Throws<ArithmeticException>(() => FixedMath.Acos(value));
    }

    [Fact]
    public void Acos_RemainsStrictOneRawUnitOutsideDomain()
    {
        Assert.Throws<ArithmeticException>(() => FixedMath.Acos(Fixed64.One + Fixed64.MinIncrement));
        Assert.Throws<ArithmeticException>(() => FixedMath.Acos(-Fixed64.One - Fixed64.MinIncrement));
    }

    #endregion

    #region Test: Atan

    [Fact]
    public void Atan_ReturnsArctangent()
    {
        var value = Fixed64.One; // tan(45°) = 1
        var result = FixedMath.Atan(value);
        Assert.Equal(Fixed64.PiOver4, result); // atan(1) = π/4
    }

    [Fact]
    public void Atan_HandlesZeroAndNegativeOneExactly()
    {
        Assert.Equal(Fixed64.Zero, FixedMath.Atan(Fixed64.Zero));
        Assert.Equal(-Fixed64.PiOver4, FixedMath.Atan(-Fixed64.One));
    }

    [Fact]
    public void Atan_Symmetry()
    {
        var value = Fixed64.FromDouble(0.5);
        var positiveResult = FixedMath.Atan(value);
        var negativeResult = FixedMath.Atan(-value);
        Assert.Equal(positiveResult, -negativeResult);
    }

    [Fact]
    public void Atan_NearZero()
    {
        var value = Fixed64.FromDouble(0.00001);
        var result = FixedMath.Atan(value);
        FixedMathTestHelper.AssertWithinRelativeTolerance(value, result); // Should be close to zero
    }

    [Fact]
    public void Atan_NearOne()
    {
        var value = Fixed64.FromDouble(0.9999);
        var result = FixedMath.Atan(value);
        var expected = Fixed64.PiOver4; // atan(1) = π/4
        FixedMathTestHelper.AssertWithinRelativeTolerance(expected, result);
    }

    [Fact]
    public void Atan_TanInverse()
    {
        var values = new[] { Fixed64.FromDouble(0.1), Fixed64.FromDouble(0.5), new Fixed64(1), new Fixed64(2) };
        foreach (var value in values)
        {
            var atanResult = FixedMath.Atan(value);
            var tanResult = FixedMath.Tan(atanResult);
            FixedMathTestHelper.AssertWithinRelativeTolerance(value, tanResult, message: $"Relative error exceeds tolerance for value {value}");
        }
    }

    [Fact]
    public void Atan_RangeLimits()
    {
        var values = new[] { new Fixed64(-10), new Fixed64(-1), new Fixed64(0), new Fixed64(1), new Fixed64(10) };
        foreach (var value in values)
        {
            var result = FixedMath.Atan(value);
            FixedMathTestHelper.AssertWithinRange(result, -Fixed64.HalfPi, Fixed64.HalfPi, $"Result {result} is out of range for input {value}");
        }
    }

    [Fact]
    public void Atan_LargeInputs()
    {
        var values = new[] { new Fixed64(1000), new Fixed64(-1000), new Fixed64(1000000), new Fixed64(-1000000) };
        foreach (var value in values)
        {
            var result = FixedMath.Atan(value);
            FixedMathTestHelper.AssertWithinRange(result, -Fixed64.HalfPi, Fixed64.HalfPi, $"Result {result} is out of range for input {value}");
        }
    }

    [Fact]
    public void Atan_MatchesReferenceAcrossLargeRange()
    {
        var values = new[]
        {
            -8.0d,
            -4.0d,
            -2.0d,
            -1.5d,
            -0.75d,
            -0.25d,
            0.25d,
            0.75d,
            1.5d,
            2.0d,
            4.0d,
            8.0d
        };

        foreach (double value in values)
        {
            var input = Fixed64.FromDouble(value);
            var expected = Fixed64.FromDouble(Math.Atan(value));

            FixedMathTestHelper.AssertWithinRelativeTolerance(
                expected,
                FixedMath.Atan(input),
                Fixed64.FromDouble(0.0005),
                $"atan({value}) exceeded tolerance.");
        }
    }

    [Fact]
    public void Atan_TinyRawValue_UsesEarlySeriesTermination()
    {
        var value = Fixed64.FromRaw(1);
        var result = FixedMath.Atan(value);

        Assert.Equal(value, result);
    }

    #endregion

    #region Test: Atan2 Method

    [Fact]
    public void Atan2_ReturnsArctangentOfQuotient()
    {
        var y = Fixed64.One;
        var x = Fixed64.One;
        var result = FixedMath.Atan2(y, x);
        Assert.Equal(Fixed64.PiOver4, result); // atan2(1, 1) = π/4
    }

    [Fact]
    public void Atan2_Symmetry()
    {
        var y = Fixed64.One;
        var x = Fixed64.One;
        var positiveResult = FixedMath.Atan2(y, x);
        var negativeResult = FixedMath.Atan2(-y, -x);
        Assert.Equal(positiveResult - Fixed64.Pi, negativeResult);
    }

    [Fact]
    public void Atan2_ZeroY()
    {
        var x = Fixed64.One;
        var result = FixedMath.Atan2(Fixed64.Zero, x);
        Assert.Equal(Fixed64.Zero, result); // atan2(0, x) should be 0 for positive x

        result = FixedMath.Atan2(Fixed64.Zero, -x);
        Assert.Equal(Fixed64.Pi, result); // atan2(0, -x) should be π for negative x
    }

    [Fact]
    public void Atan2_ZeroX()
    {
        var y = Fixed64.One;
        var result = FixedMath.Atan2(y, Fixed64.Zero);
        Assert.Equal(Fixed64.HalfPi, result); // atan2(y, 0) should be π/2 for positive y

        result = FixedMath.Atan2(-y, Fixed64.Zero);
        Assert.Equal(-Fixed64.HalfPi, result); // atan2(-y, 0) should be -π/2 for negative y
    }

    [Fact]
    public void Atan2_ZeroXAndZeroY_ReturnsZero()
    {
        var result = FixedMath.Atan2(Fixed64.Zero, Fixed64.Zero);
        Assert.Equal(Fixed64.Zero, result);
    }

    [Fact]
    public void Atan2_Quadrants()
    {
        var result = FixedMath.Atan2(Fixed64.One, Fixed64.One); // Q1
        FixedMathTestHelper.AssertWithinRange(result, Fixed64.Zero, Fixed64.HalfPi);

        result = FixedMath.Atan2(Fixed64.One, -Fixed64.One); // Q2
        FixedMathTestHelper.AssertWithinRange(result, Fixed64.HalfPi, Fixed64.Pi);

        result = FixedMath.Atan2(-Fixed64.One, -Fixed64.One); // Q3
        FixedMathTestHelper.AssertWithinRange(result, -Fixed64.Pi, -Fixed64.HalfPi);

        result = FixedMath.Atan2(-Fixed64.One, Fixed64.One); // Q4
        FixedMathTestHelper.AssertWithinRange(result, -Fixed64.HalfPi, -Fixed64.Zero);
    }

    [Fact]
    public void Atan2_SpecificAngles()
    {
        FixedMathTestHelper.AssertWithinRelativeTolerance(Fixed64.PiOver4, FixedMath.Atan2(Fixed64.One, Fixed64.One)); // 45 degrees
        FixedMathTestHelper.AssertWithinRelativeTolerance(-Fixed64.PiOver4, FixedMath.Atan2(-Fixed64.One, Fixed64.One)); // -45 degrees
        FixedMathTestHelper.AssertWithinRelativeTolerance(3 * Fixed64.PiOver4, FixedMath.Atan2(Fixed64.One, -Fixed64.One)); // 135 degrees
        FixedMathTestHelper.AssertWithinRelativeTolerance(-3 * Fixed64.PiOver4, FixedMath.Atan2(-Fixed64.One, -Fixed64.One)); // -135 degrees          
    }

    [Fact]
    public void Atan2_LargeValues()
    {
        var largeValue = new Fixed64(1000000);
        var result = FixedMath.Atan2(largeValue, largeValue);
        FixedMathTestHelper.AssertWithinRelativeTolerance(Fixed64.PiOver4, result);  // atan2(1000000, 1000000) should be π/4

        result = FixedMath.Atan2(-largeValue, -largeValue);
        FixedMathTestHelper.AssertWithinRelativeTolerance(-3 * Fixed64.PiOver4, result);  // atan2(-1000000, -1000000) should be -3π/4
    }

    #endregion

    #region Test: SinToCos Method

    [Fact]
    public void SinToCos_ReturnsCosine()
    {
        var sinValue = Fixed64.One; // sin(90°) = 1
        var result = FixedMath.SinToCos(sinValue);
        Assert.Equal(Fixed64.Zero, result); // cos(90°) = 0
    }

    #endregion

    private static Fixed64 MultiplyDivideOracle(long leftRaw, long rightRaw, long divisorRaw)
    {
        BigInteger numerator = (BigInteger)leftRaw * rightRaw;
        BigInteger denominator = divisorRaw;
        bool negative = (numerator.Sign < 0) != (denominator.Sign < 0);
        numerator = BigInteger.Abs(numerator);
        denominator = BigInteger.Abs(denominator);

        BigInteger quotient = BigInteger.DivRem(numerator, denominator, out BigInteger remainder);
        BigInteger twiceRemainder = remainder << 1;
        if (twiceRemainder > denominator || (twiceRemainder == denominator && !quotient.IsEven))
            quotient++;

        if (negative)
            quotient = -quotient;

        if (quotient > long.MaxValue)
            return Fixed64.MaxValue;
        if (quotient < long.MinValue)
            return Fixed64.MinValue;

        return Fixed64.FromRaw((long)quotient);
    }

    private static void AssertExactHalfRemainder(
        long leftRaw,
        long rightRaw,
        long divisorRaw,
        bool expectedLowerQuotientEven)
    {
        BigInteger numerator = BigInteger.Abs((BigInteger)leftRaw * rightRaw);
        BigInteger divisor = BigInteger.Abs(divisorRaw);
        BigInteger quotient = BigInteger.DivRem(numerator, divisor, out BigInteger remainder);

        Assert.Equal(divisor, remainder << 1);
        Assert.Equal(expectedLowerQuotientEven, quotient.IsEven);
    }

    private static void AssertClosestHalfRemainder(
        long leftRaw,
        long rightRaw,
        long divisorRaw,
        bool expectedAboveHalf)
    {
        BigInteger factor = BigInteger.Abs(rightRaw);
        BigInteger divisor = BigInteger.Abs(divisorRaw);
        BigInteger gcd = BigInteger.GreatestCommonDivisor(factor, divisor);
        BigInteger remainder = BigInteger.Abs((BigInteger)leftRaw * rightRaw) % divisor;
        BigInteger twiceRemainder = remainder << 1;

        Assert.Equal(new BigInteger(8), gcd);
        Assert.Equal(gcd, BigInteger.Abs(twiceRemainder - divisor));
        Assert.Equal(expectedAboveHalf, twiceRemainder > divisor);
    }
}
