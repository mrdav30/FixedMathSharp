//=======================================================================
// FixedMath.cs
//=======================================================================
// MIT License, Copyright (c) 2024-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;

namespace FixedMathSharp;

/// <summary>
/// A static class that provides a variety of fixed-point math functions.
/// Fixed-point numbers are represented as <see cref="Fixed64"/>.
/// </summary>
public static partial class FixedMath
{
    #region Fields and Constants

    /// <summary>
    /// Represents the number of bits to shift for fixed-point representation.
    /// </summary>
    public const int SHIFT_AMOUNT_I = 32;
    /// <summary>
    /// Represents the maximum value that can be produced by left-shifting 1 by SHIFT_AMOUNT_I bits and subtracting 1.
    /// </summary>
    /// <remarks>
    /// This constant is typically used as a bitmask to extract or limit values to the range
    /// defined by SHIFT_AMOUNT_I. 
    /// The value is always non-negative and fits within a 32-bit unsigned
    /// integer.
    /// </remarks>
    public const uint MAX_SHIFTED_AMOUNT_UI = (uint)((1L << SHIFT_AMOUNT_I) - 1);
    /// <summary>
    /// Represents a bitmask with all bits set except for the lowest SHIFT_AMOUNT_I bits.
    /// </summary>
    /// <remarks>
    /// This constant is typically used to isolate or clear the lower SHIFT_AMOUNT_I bits of
    /// an unsigned 64-bit value. 
    /// The value of SHIFT_AMOUNT_I determines how many least significant bits are masked out.
    /// </remarks>
    public const ulong MASK_UL = (ulong)(ulong.MaxValue << SHIFT_AMOUNT_I);

    /// <summary>
    /// Represents the largest possible value for a 64-bit fixed-point number.
    /// </summary>
    /// <remarks>
    /// Use this constant to perform comparisons or to initialize variables that require the
    /// maximum representable value for a 64-bit fixed-point type.
    /// </remarks>
    public const long MAX_VALUE_L = long.MaxValue;
    /// <summary>
    /// Represents the smallest possible value for a 64-bit fixed-point number.
    /// </summary>
    /// <remarks>
    /// Use this constant to check for underflow conditions or to initialize variables that
    /// require the minimum representable value for a 64-bit fixed-point type.
    /// </remarks>
    public const long MIN_VALUE_L = long.MinValue;

    /// <summary>
    /// Represents the value 1 shifted left by the number of bits specified by SHIFT_AMOUNT_I.
    /// </summary>
    public const long ONE_L = 1L << SHIFT_AMOUNT_I;

    internal const double MIN_RAW_D = -9223372036854775808d;
    internal const double MAX_RAW_EXCLUSIVE_D = 9223372036854775808d;

    // Precomputed scale factors only for performance-critical scenarios to avoid division at runtime

    /// <summary>
    /// Represents the precomputed scale factor used for floating-point calculations.
    /// </summary>
    /// <remarks>
    /// This constant is intended only for converting fixed-point values to floating-point representations in performance-critical scenarios.
    /// </remarks>
    public const float SCALE_FACTOR_F = 1.0f / ONE_L;
    /// <summary>
    /// Represents the precomputed scale factor used for double-precision calculations.
    /// </summary>
    /// <remarks>
    /// This constant is intended only for converting fixed-point values to double-precision representations in performance-critical scenarios.
    /// </remarks>
    public const double SCALE_FACTOR_D = 1.0 / ONE_L;
    /// <summary>
    /// Represents the precomputed scale factor used for decimal calculations.
    /// </summary>
    /// <remarks>
    /// This constant is intended only for converting fixed-point values to decimal representations in performance-critical scenarios.
    /// </remarks>
    public const decimal SCALE_FACTOR_M = 1.0m / ONE_L;

    /// <summary>
    /// The smallest non-zero raw increment representable by Fixed64.
    /// </summary>
    public const long MIN_INCREMENT_L = 1L;

    /// <summary>
    /// Default tolerance for fuzzy comparisons.
    /// Approximately 2^-24 (~5.96e-8) in value space.
    /// </summary>
    public const long DEFAULT_TOLERANCE_L = 1L << (SHIFT_AMOUNT_I - 24);


    #endregion

    #region FixedMath Operations

    /// <summary>Compares the exact products of two pairs of unsigned 64-bit integers.</summary>
    /// <param name="leftFirst">First factor of the left product.</param>
    /// <param name="leftSecond">Second factor of the left product.</param>
    /// <param name="rightFirst">First factor of the right product.</param>
    /// <param name="rightSecond">Second factor of the right product.</param>
    /// <returns>A negative value if the left product is smaller, zero if the products are equal,
    /// or a positive value if the left product is larger. The comparison retains all 128 product bits.</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static int CompareUnsignedProducts(ulong leftFirst, ulong leftSecond, ulong rightFirst, ulong rightSecond)
    {
        Fixed64.Multiply64To128(leftFirst, leftSecond, out ulong leftHigh, out ulong leftLow);
        Fixed64.Multiply64To128(rightFirst, rightSecond, out ulong rightHigh, out ulong rightLow);
        return leftHigh == rightHigh ? leftLow.CompareTo(rightLow) : leftHigh.CompareTo(rightHigh);
    }

    /// <summary>
    /// Produces a value with the magnitude of the first argument and the sign of the second argument.
    /// </summary>
    /// <param name="x">The value supplying the magnitude.</param>
    /// <param name="y">The value supplying the sign. Zero selects the nonnegative magnitude.</param>
    /// <returns>The signed magnitude. The magnitude of <see cref="Fixed64.MinValue"/> saturates to <see cref="Fixed64.MaxValue"/> before the sign is applied.</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Fixed64 CopySign(Fixed64 x, Fixed64 y) =>
        y >= Fixed64.Zero ? x.Abs() : -x.Abs();

    /// <summary>
    /// Clamps value between 0 and 1 and returns value.
    /// </summary>
    /// <param name="value">The value to clamp.</param>
    /// <returns>The value limited to the inclusive interval [0, 1].</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Fixed64 Clamp01(Fixed64 value) =>
        value < Fixed64.Zero ? Fixed64.Zero : value > Fixed64.One ? Fixed64.One : value;

    /// <summary>
    /// Clamps a fixed-point value between the given minimum and maximum values.
    /// </summary>
    /// <param name="f1">The value to clamp.</param>
    /// <param name="min">The inclusive minimum. Use a value less than or equal to <paramref name="max"/>.</param>
    /// <param name="max">The inclusive maximum.</param>
    /// <returns>The minimum if the input is below it, the maximum if the input is above it, or the input otherwise.</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Fixed64 Clamp(Fixed64 f1, Fixed64 min, Fixed64 max) =>
        f1 < min ? min : f1 > max ? max : f1;

    /// <summary>
    /// Clamps a value to the inclusive range [min, max].
    /// </summary>
    /// <typeparam name="T">The type of the value, must implement <see cref="IComparable{T}"/>.</typeparam>
    /// <param name="value">The value to clamp.</param>
    /// <param name="min">The inclusive minimum. Use a value that compares less than or equal to <paramref name="max"/>.</param>
    /// <param name="max">The inclusive maximum.</param>
    /// <returns>The clamped value.</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static T Clamp<T>(T value, T min, T max) where T : IComparable<T>
    {
        if (value.CompareTo(max) > 0) return max;
        if (value.CompareTo(min) < 0) return min;
        return value;
    }

    /// <summary>
    /// Clamps the value between -1 and 1 inclusive.
    /// </summary>
    /// <param name="f1">The Fixed64 value to clamp.</param>
    /// <returns>Returns a value clamped between -1 and 1.</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Fixed64 ClampOne(Fixed64 f1) =>
         f1 > Fixed64.One ? Fixed64.One : f1 < -Fixed64.One ? -Fixed64.One : f1;

    /// <summary>
    /// Returns the absolute value of a Fixed64 number.
    /// </summary>
    /// <param name="value">The signed input.</param>
    /// <returns>The nonnegative magnitude, saturated to <see cref="Fixed64.MaxValue"/> for <see cref="Fixed64.MinValue"/>.</returns>
    public static Fixed64 Abs(Fixed64 value)
    {
        // For the minimum value, return the max to avoid overflow
        if (value.m_rawValue == MIN_VALUE_L)
            return new Fixed64(MAX_VALUE_L);

        // Use branchless absolute value calculation
        long mask = value.m_rawValue >> 63; // If negative, mask will be all 1s; if positive, all 0s
        return Fixed64.FromRaw((value.m_rawValue + mask) ^ mask);
    }

    /// <summary>
    /// Rounds a fixed-point value toward positive infinity.
    /// </summary>
    /// <param name="value">The value to round.</param>
    /// <returns>The ceiling, or <see cref="Fixed64.MaxValue"/> if the ceiling exceeds the representable range.</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Fixed64 Ceil(Fixed64 value)
    {
        bool hasFractionalPart = (value.m_rawValue & MAX_SHIFTED_AMOUNT_UI) != 0;
        return hasFractionalPart ? value.Floor() + Fixed64.One : value;
    }

    /// <summary>
    /// Rounds a fixed-point value toward negative infinity.
    /// </summary>
    /// <param name="value">The value to round.</param>
    /// <returns>The largest integer less than or equal to <paramref name="value"/>.</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Fixed64 Floor(Fixed64 value) =>
        Fixed64.FromRaw((long)((ulong)value.m_rawValue & MASK_UL));

    /// <summary>
    /// Returns the larger of two fixed-point values.
    /// </summary>
    /// <param name="a">The first value.</param>
    /// <param name="b">The second value.</param>
    /// <returns>The greater value, or either value when they are equal.</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Fixed64 Max(Fixed64 a, Fixed64 b) => a > b ? a : b;

    /// <summary>
    /// Returns the smaller of two fixed-point values.
    /// </summary>
    /// <param name="a">The first value.</param>
    /// <param name="b">The second value.</param>
    /// <returns>The lesser value, or either value when they are equal.</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Fixed64 Min(Fixed64 a, Fixed64 b) => a < b ? a : b;

    /// <summary>
    /// Returns the arithmetic average of three fixed-point values without intermediate overflow.
    /// </summary>
    /// <param name="first">The first value.</param>
    /// <param name="second">The second value.</param>
    /// <param name="third">The third value.</param>
    /// <returns>The arithmetic mean rounded to the nearest representable value.</returns>
    /// <remarks>
    /// The exact raw Q32.32 sum is divided by three and rounded to the nearest raw value.
    /// </remarks>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Fixed64 Average(Fixed64 first, Fixed64 second, Fixed64 third)
    {
        long quotient = first.m_rawValue / 3
            + second.m_rawValue / 3
            + third.m_rawValue / 3;
        int remainder = (int)(
            first.m_rawValue % 3
            + second.m_rawValue % 3
            + third.m_rawValue % 3);

        quotient += remainder / 3;
        int residual = remainder % 3;
        if (residual == 2)
            quotient++;
        else if (residual == -2)
            quotient--;

        return Fixed64.FromRaw(quotient);
    }

    /// <summary>
    /// Returns the arithmetic midpoint of two fixed-point values without intermediate overflow.
    /// </summary>
    /// <param name="left">The first value.</param>
    /// <param name="right">The second value.</param>
    /// <returns>The representable value nearest the midpoint.</returns>
    /// <remarks>
    /// A midpoint exactly between two raw Q32.32 values is rounded to the nearest even raw value.
    /// </remarks>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Fixed64 Midpoint(Fixed64 left, Fixed64 right)
    {
        long floor = (left.m_rawValue & right.m_rawValue)
            + ((left.m_rawValue ^ right.m_rawValue) >> 1);
        long tieToEvenCorrection = (left.m_rawValue ^ right.m_rawValue) & floor & 1L;
        return Fixed64.FromRaw(floor + tieToEvenCorrection);
    }

    /// <summary>
    /// Rounds a fixed-point number to the nearest integer.
    /// </summary>
    /// <param name="value">The value to round.</param>
    /// <param name="mode">The tie rule. <see cref="MidpointRounding.AwayFromZero"/> rounds ties away from zero. All other modes round ties to even.</param>
    /// <returns>The rounded value, or <see cref="Fixed64.MaxValue"/> if the rounded integer exceeds the representable range.</returns>
    public static Fixed64 Round(Fixed64 value, MidpointRounding mode = MidpointRounding.ToEven)
    {
        long fractionalPart = value.m_rawValue & MAX_SHIFTED_AMOUNT_UI;
        Fixed64 integralPart = value.Floor();
        if (fractionalPart < Fixed64.Half.m_rawValue)
            return integralPart;

        if (fractionalPart > Fixed64.Half.m_rawValue)
            return integralPart + Fixed64.One;

        // When value is exactly Fixed64.Halfway between two numbers
        return mode switch
        {
            // For negative midpoints, Floor() is already away from zero
            MidpointRounding.AwayFromZero => value.m_rawValue > 0 ? integralPart + Fixed64.One : integralPart,
            // Rounds to the nearest even number (default behavior)
            _ => (integralPart.m_rawValue & ONE_L) == 0 ? integralPart : integralPart + Fixed64.One,
        };
    }

    /// <summary>
    /// Rounds a fixed-point number to the nearest value on a decimal grid.
    /// </summary>
    /// <param name="value">The value to round.</param>
    /// <param name="decimalPlaces">The number of decimal places, from zero through nine.</param>
    /// <param name="mode">The decimal midpoint rule. <see cref="MidpointRounding.AwayFromZero"/> rounds ties away from zero. All other modes round ties to even.</param>
    /// <returns>The decimal-grid result encoded in Q32.32, with saturation at the representable limits.</returns>
    /// <remarks>Decimal rounding uses the exact stored value. Conversion back to Q32.32 rounds to the nearest raw unit, with ties to even.</remarks>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="decimalPlaces"/> is outside the supported range.</exception>
    public static Fixed64 RoundToPrecision(Fixed64 value, int decimalPlaces, MidpointRounding mode = MidpointRounding.ToEven)
    {
        if (decimalPlaces < 0 || decimalPlaces >= Pow10Lookup.Length)
            throw new ArgumentOutOfRangeException(nameof(decimalPlaces), "Decimal places out of range.");
        if (decimalPlaces == 0)
            return Round(value, mode);

        ulong factor = (ulong)Pow10Lookup[decimalPlaces];
        long raw = value.m_rawValue;
        ulong magnitude = Fixed64.AbsToUInt64(raw);

        // Scaling the whole and fractional words separately keeps each product within 64 bits.
        ulong scaledFraction = (magnitude & MAX_SHIFTED_AMOUNT_UI) * factor;
        ulong decimalUnits = (magnitude >> SHIFT_AMOUNT_I) * factor + (scaledFraction >> SHIFT_AMOUNT_I);
        ulong fraction = scaledFraction & MAX_SHIFTED_AMOUNT_UI;
        ulong half = (ulong)Fixed64.Half.m_rawValue;
        if (fraction > half || (fraction == half && (mode == MidpointRounding.AwayFromZero || (decimalUnits & 1UL) != 0UL)))
            decimalUnits++;

        // The 2^31 magnitude limit lies on every decimal grid, so the raw quotient is at most 2^63.
        ulong quotient = Fixed64.Divide128By64(decimalUnits >> (64 - SHIFT_AMOUNT_I),
            decimalUnits << SHIFT_AMOUNT_I, factor, out ulong remainder);
        ulong complement = factor - remainder;
        return Fixed64.RoundAndApplySign(quotient, remainder >= complement, remainder != complement, raw < 0L, out _);
    }

    /// <summary>
    /// Squares the Fixed64 value.
    /// </summary>
    /// <param name="value">The Fixed64 value to square.</param>
    /// <returns>The squared value.</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Fixed64 Squared(Fixed64 value) => value * value;

    /// <summary>
    /// Performs a smooth step interpolation using a cubic Hermite curve between two values.
    /// </summary>
    /// <remarks>
    /// The interpolation follows a cubic Hermite curve where the function starts at <paramref name="a"/>,
    /// accelerates, and then decelerates towards <paramref name="b"/>, ensuring smooth transitions.
    /// </remarks>
    /// <param name="a">The starting value.</param>
    /// <param name="b">The ending value.</param>
    /// <param name="t">A value between 0 and 1 that represents the interpolation factor.</param>
    /// <returns>The interpolated value between <paramref name="a"/> and <paramref name="b"/>.</returns>
    public static Fixed64 SmoothStep(Fixed64 a, Fixed64 b, Fixed64 t)
    {
        if (t.m_rawValue <= 0)
            return a;
        if (t.m_rawValue >= ONE_L)
            return b;

        Fixed64 t2 = t * t;
        Fixed64 t3 = t2 * t;
        return a + (b - a) * (Fixed64.Three * t2 - Fixed64.Two * t3);
    }

    /// <summary>
    /// Performs cubic interpolation between two points with tangents at those points.
    /// </summary>
    /// <param name="p0">The first point.</param>
    /// <param name="p1">The second point.</param>
    /// <param name="m0">The tangent at <paramref name="p0"/>.</param>
    /// <param name="m1">The tangent at <paramref name="p1"/>.</param>
    /// <param name="t">A value between 0 and 1 that represents the interpolation factor.</param>
    /// <returns>The interpolated value between <paramref name="p0"/> and <paramref name="p1"/>.</returns>
    public static Fixed64 CubicInterpolate(Fixed64 p0, Fixed64 p1, Fixed64 m0, Fixed64 m1, Fixed64 t)
    {
        Fixed64 t2 = t * t;
        Fixed64 t3 = t2 * t;
        return (Fixed64.Two * p0 - Fixed64.Two * p1 + m0 + m1) * t3
             + (-Fixed64.Three * p0 + Fixed64.Three * p1 - Fixed64.Two * m0 - m1) * t2
             + m0 * t + p0;
    }

    /// <summary>
    /// Linearly interpolates between two fixed-point values based on a given interpolation factor.
    /// </summary>
    /// <param name="from">The starting value.</param>
    /// <param name="to">The ending value.</param>
    /// <param name="t">A value between 0 and 1 that represents the interpolation factor.</param>
    /// <returns>The interpolated value between <paramref name="from"/> and <paramref name="to"/>.</returns>
    /// <remarks>
    /// The interpolation is clamped between <paramref name="from"/> and <paramref name="to"/> based on the value of <paramref name="t"/>.
    /// If <paramref name="t"/> is less than 0, the result is <paramref name="from"/>. If <paramref name="t"/> is greater than 1, the result is <paramref name="to"/>.
    /// </remarks>
    public static Fixed64 Lerp(Fixed64 from, Fixed64 to, Fixed64 t) =>
        Fixed64.LerpFullDomain(from, to, t);

    /// <summary>
    /// Computes the interpolated point along a Catmull-Rom spline given four control points.
    /// </summary>
    /// <param name="p0">The first control point.</param>
    /// <param name="p1">The second control point.</param>
    /// <param name="p2">The third control point.</param>
    /// <param name="p3">The fourth control point.</param>
    /// <param name="t">Interpolation factor between 0 and 1.</param>
    /// <returns>The interpolated point on the spline.</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Fixed64 CatmullRom(Fixed64 p0, Fixed64 p1, Fixed64 p2, Fixed64 p3, Fixed64 t)
    {
        Fixed64 t2 = t * t;
        Fixed64 t3 = t2 * t;
        return ((-t3 + 2 * t2 - t) * p0 +
             (3 * t3 - 5 * t2 + 2) * p1 +
             (-3 * t3 + 4 * t2 + t) * p2 +
             (t3 - t2) * p3) / 2;
    }

    /// <summary>
    /// Performs a Hermite interpolation between two Fixed64 values, using the specified tangents and interpolation amount.
    /// </summary>
    /// <param name="value1">The first value.</param>
    /// <param name="tangent1">The tangent at the first value.</param>
    /// <param name="value2">The second value.</param>
    /// <param name="tangent2">The tangent at the second value.</param>
    /// <param name="amount">The interpolation amount.</param>
    /// <returns>The Hermite spline interpolated value.</returns>
    public static Fixed64 HermiteSpline(
        Fixed64 value1,
        Fixed64 tangent1,
        Fixed64 value2,
        Fixed64 tangent2,
        Fixed64 amount)
    {
        if ((amount - Fixed64.Zero).LessThanEpsilon())
            return value1;

        if ((amount - Fixed64.One).LessThanEpsilon())
            return value2;

        Fixed64 v1 = value1, v2 = value2, t1 = tangent1, t2 = tangent2, s = amount;
        Fixed64 sCubed = s * s * s;
        Fixed64 sSquared = s * s;
        Fixed64 result = (
            ((2 * v1 - 2 * v2 + t2 + t1) * sCubed) +
            ((3 * v2 - 3 * v1 - 2 * t1 - t2) * sSquared) +
            (t1 * s) +
            v1
        );

        return result;
    }

    /// <summary>
    /// Adds two fixed-point numbers by adding their raw Q32.32 payloads without saturation.
    /// </summary>
    /// <param name="x">The first addend.</param>
    /// <param name="y">The second addend.</param>
    /// <returns>The raw sum interpreted as a Q32.32 value.</returns>
    /// <remarks>
    /// This is an unchecked hot-path helper. Use it only when the raw sum is known to fit in
    /// <see cref="long"/> or raw wraparound is an intentional part of the algorithm. Use
    /// <see cref="Fixed64.op_Addition(Fixed64, Fixed64)"/> for the public saturating add contract.
    /// </remarks>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Fixed64 FastAdd(Fixed64 x, Fixed64 y) => Fixed64.FromRaw(x.m_rawValue + y.m_rawValue);

    /// <summary>
    /// Subtracts two fixed-point numbers by subtracting their raw Q32.32 payloads without saturation.
    /// </summary>
    /// <param name="x">The minuend.</param>
    /// <param name="y">The subtrahend.</param>
    /// <returns>The raw difference interpreted as a Q32.32 value.</returns>
    /// <remarks>
    /// This is an unchecked hot-path helper. Use it only when the raw difference is known to fit in
    /// <see cref="long"/> or raw wraparound is an intentional part of the algorithm. Use
    /// <see cref="Fixed64.op_Subtraction(Fixed64, Fixed64)"/> for the public saturating subtract contract.
    /// </remarks>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Fixed64 FastSub(Fixed64 x, Fixed64 y) => Fixed64.FromRaw(x.m_rawValue - y.m_rawValue);

    /// <summary>
    /// Multiplies two fixed-point numbers using unchecked Q32.32 partial products.
    /// </summary>
    /// <param name="x">The first factor.</param>
    /// <param name="y">The second factor.</param>
    /// <returns>The product with the low fractional bits discarded. A product outside the representable range wraps.</returns>
    /// <remarks>
    /// This is an unchecked hot-path helper. It skips the full-width overflow/saturation path used by
    /// <see cref="Fixed64.op_Multiply(Fixed64, Fixed64)"/> and truncates discarded fractional bits instead
    /// of applying the operator's round-half-to-even behavior. Use it only when inputs are constrained and
    /// that precision tradeoff is acceptable. Integral operands take a direct raw multiplication path.
    /// </remarks>
    public static Fixed64 FastMul(Fixed64 x, Fixed64 y)
    {
        long xl = x.m_rawValue;
        long yl = y.m_rawValue;

        if ((xl & MAX_SHIFTED_AMOUNT_UI) == 0)
            return Fixed64.FromRaw((xl >> SHIFT_AMOUNT_I) * yl);

        if ((yl & MAX_SHIFTED_AMOUNT_UI) == 0)
            return Fixed64.FromRaw((yl >> SHIFT_AMOUNT_I) * xl);

        // Split values into high and low bits for long multiplication
        ulong xlo = (ulong)(xl & MAX_SHIFTED_AMOUNT_UI);
        long xhi = xl >> SHIFT_AMOUNT_I;
        ulong ylo = (ulong)(yl & MAX_SHIFTED_AMOUNT_UI);
        long yhi = yl >> SHIFT_AMOUNT_I;

        // Perform partial products
        ulong lolo = xlo * ylo;
        long lohi = (long)xlo * yhi;
        long hilo = xhi * (long)ylo;
        long hihi = xhi * yhi;

        // Combine the results
        ulong loResult = lolo >> SHIFT_AMOUNT_I;
        long midResult1 = lohi;
        long midResult2 = hilo;
        long hiResult = hihi << SHIFT_AMOUNT_I;

        long sum = (long)loResult + midResult1 + midResult2 + hiResult;
        return Fixed64.FromRaw(sum);
    }

    /// <summary>
    /// Divides two fixed-point numbers with an optimized path for known-positive divisors.
    /// </summary>
    /// <param name="x">The dividend.</param>
    /// <param name="y">The divisor.</param>
    /// <returns>The quotient rounded to the nearest representable value with ties to even and saturated at the representable endpoints.</returns>
    /// <exception cref="DivideByZeroException"><paramref name="y"/> is zero.</exception>
    /// <remarks>
    /// This helper preserves the same deterministic rounding, divide-by-zero, and saturation semantics
    /// as <see cref="Fixed64.op_Division(Fixed64, Fixed64)"/>. The fast path is only used when
    /// <paramref name="y"/> is positive; non-positive divisors fall back to the guarded division operator.
    /// Prefer the operator unless the divisor positivity invariant is already proven by the caller.
    /// </remarks>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Fixed64 FastDiv(Fixed64 x, Fixed64 y)
    {
        long xl = x.m_rawValue;
        long yl = y.m_rawValue;

        if (yl <= 0)
            return x / y;

        return Fixed64.DivideMagnitude(
            Fixed64.AbsToUInt64(xl),
            (ulong)yl,
            xl < 0);
    }

    /// <summary>
    /// Computes the raw remainder of two fixed-point numbers without special-case guards.
    /// </summary>
    /// <param name="x">The dividend.</param>
    /// <param name="y">The divisor.</param>
    /// <returns>The raw signed remainder interpreted as a Q32.32 value.</returns>
    /// <exception cref="DivideByZeroException"><paramref name="y"/> is zero.</exception>
    /// <exception cref="OverflowException"><paramref name="x"/> is <see cref="Fixed64.MinValue"/> and <paramref name="y"/> is negative one raw unit.</exception>
    /// <remarks>
    /// This is an unchecked hot-path helper. It delegates directly to the raw <see cref="long"/> remainder
    /// operation, so raw zero divisors and integer edge cases follow runtime integer remainder behavior.
    /// Use <see cref="Fixed64.op_Modulus(Fixed64, Fixed64)"/> for the public guarded remainder contract.
    /// </remarks>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Fixed64 FastMod(Fixed64 x, Fixed64 y) => Fixed64.FromRaw(x.m_rawValue % y.m_rawValue);

    /// <summary>
    /// Steps a fixed-point value toward a target.
    /// </summary>
    /// <param name="from">The current value.</param>
    /// <param name="to">The target value.</param>
    /// <param name="maxAmount">The maximum step in the same units as the input. Use a nonnegative amount to approach the target.</param>
    /// <returns>The stepped value, limited at the target. A negative step moves away from a distinct target subject to saturation.</returns>
    public static Fixed64 MoveTowards(Fixed64 from, Fixed64 to, Fixed64 maxAmount)
    {
        if (from < to)
        {
            from += maxAmount;
            if (from > to)
                from = to;
        }
        else if (from > to)
        {
            from -= maxAmount;
            if (from < to)
                from = to;
        }

        return Fixed64.FromRaw(from.m_rawValue);
    }

    #endregion
}
