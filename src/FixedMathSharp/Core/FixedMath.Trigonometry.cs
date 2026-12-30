//=======================================================================
// FixedMath.Trigonometry.cs
//=======================================================================
// MIT License, Copyright (c) 2024-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;

namespace FixedMathSharp;

/// <content>
/// Trigonometric, logarithmic, and related constants/lookup tables for fixed-point math,
/// along with sine/cosine/asin approximation coefficients used by FixedMath.
/// </content>
public static partial class FixedMath
{
    #region Fields and Constants

    private static readonly int[] s_pow10Lookup = {
            1,           // 10^0
            10,          // 10^1
            100,         // 10^2
            1000,        // 10^3
            10000,       // 10^4
            100000,      // 10^5
            1000000,     // 10^6
            10000000,    // 10^7
            100000000,   // 10^8
            1000000000,  // 10^9
        };

    /// <summary>
    /// Provides a lookup table of integer powers of 10 from 10^0 to 10^9.
    /// </summary>
    /// <value>A read-only view over the shared table. Each index is the exponent. Calls do not invalidate the view.</value>
    public static ReadOnlySpan<int> Pow10Lookup => s_pow10Lookup;

    // Trigonometric and logarithmic constants

    internal const double PI_DOUBLE = 3.14159265358979323846d;
    /// <summary>
    /// Represents the mathematical constant π (pi).
    /// </summary>
    /// <remarks>The value is approximately 3.14159265358979323846.</remarks>
    internal const long PI_LONG = (long)(PI_DOUBLE * ONE_L);

    internal const double LN2_DOUBLE = 0.6931471805599453d;
    /// <summary>
    /// Represents the mathematical constant natural logarithm of 2 (ln(2)).
    /// </summary>
    /// <remarks>The value is approximately 0.6931471805599453.</remarks>
    internal const long LN2_LONG = (long)(LN2_DOUBLE * ONE_L);

    // Asin Padé approximations
    internal const double PADE_A1_DOUBLE = 0.183320102d;
    internal const long PADE_A1_LONG = (long)(PADE_A1_DOUBLE * ONE_L);
    internal const double PADE_A2_DOUBLE = 0.0218804099d;
    internal const long PADE_A2_LONG = (long)(PADE_A2_DOUBLE * ONE_L);

    // Minimax sine coefficients for [0, pi/4].
    internal const long SIN_COEFF_3_LONG = 715827922L;
    internal const long SIN_COEFF_5_LONG = 35789249L;
    internal const long SIN_COEFF_7_LONG = 841334L;

    // Nearest Q32.32 Taylor coefficients for cosine on [0, pi/4].
    internal const long COS_COEFF_2_LONG = 2147483648L; // round(2^32 / 2!)
    internal const long COS_COEFF_4_LONG = 178956971L;  // round(2^32 / 4!)
    internal const long COS_COEFF_6_LONG = 5965232L;    // round(2^32 / 6!)
    internal const long COS_COEFF_8_LONG = 106522L;     // round(2^32 / 8!)

    /// <summary>
    /// Gets the conservative absolute approximation-error bound for
    /// <see cref="Sin(Fixed64)"/> and <see cref="Cos(Fixed64)"/> when the
    /// input is already canonical in [-π, π].
    /// </summary>
    /// <remarks>
    /// The bound includes the degree-8 cosine remainder on [0, π/4],
    /// coefficient quantization, fixed-point Horner rounding, and the tuned
    /// sine approximation error. Raw-neighborhood and principal-range tests
    /// validate range-reduction seams independently of exact anchors.
    ///
    /// This bound does not include phase error accumulated while reducing a
    /// large multi-turn input by the fixed-point approximation of 2π. A
    /// consumer propagating a strict error budget must canonicalize its
    /// angle before turns accumulate or account for that phase error too.
    ///
    /// Consumers that propagate sine/cosine error through rotations must
    /// also account for their own multiply, add, and normalization error.
    /// </remarks>
    /// <value>2,048 raw units of absolute error for the canonical angle range.</value>
    public static Fixed64 CanonicalSinCosErrorBound => Fixed64.FromRaw(DEFAULT_TOLERANCE_L * 8);

    private static readonly long[] s_pow2PositiveFractionLookup =
    {
            6074001000L,
            5107605667L,
            4683695048L,
            4485121744L,
            4389014833L,
            4341736423L,
            4318288544L,
            4306612134L,
            4300785774L,
            4297875550L,
            4296421177L,
            4295694175L,
            4295330720L,
            4295149004L,
            4295058149L,
            4295012722L,
            4294990009L,
            4294978653L,
            4294972974L,
            4294970135L,
            4294968716L,
            4294968006L,
            4294967651L,
            4294967473L,
            4294967385L,
            4294967340L,
            4294967318L,
            4294967307L,
            4294967302L,
            4294967299L,
            4294967297L,
            4294967297L
        };

    private static readonly long[] s_pow2NegativeFractionLookup =
    {
            3037000500L,
            3611622603L,
            3938502376L,
            4112874773L,
            4202935003L,
            4248701965L,
            4271771996L,
            4283353945L,
            4289156690L,
            4292061010L,
            4293513907L,
            4294240540L,
            4294603903L,
            4294785595L,
            4294876445L,
            4294921870L,
            4294944583L,
            4294955939L,
            4294961618L,
            4294964457L,
            4294965876L,
            4294966586L,
            4294966941L,
            4294967119L,
            4294967207L,
            4294967252L,
            4294967274L,
            4294967285L,
            4294967290L,
            4294967293L,
            4294967295L,
            4294967295L
        };

    /// <summary>
    /// Squared magnitudes at or below this value use component scaling so
    /// fixed-point squaring cannot dominate the normalized direction's
    /// relative error.
    /// </summary>
    internal static readonly Fixed64 ScaleSafeMagnitudeSquaredThreshold = Fixed64.FromFraction(1, 256);

    /// <summary>
    /// Magnitudes at or below this value normalize in scale-relative
    /// coordinates so quantizing the final scalar length cannot distort
    /// component ratios.
    /// </summary>
    internal static readonly Fixed64 ScaleSafeMagnitudeThreshold = Fixed64.FromFraction(1, 16);

    #endregion

    #region FixedTrigonometry Operations

    /// <summary>
    /// Raises a nonnegative fixed-point base to a fixed-point power.
    /// </summary>
    /// <param name="b">The base. A negative base is accepted only with a zero exponent.</param>
    /// <param name="exp">The exponent.</param>
    /// <returns>
    /// One for a zero exponent, zero for a zero base with a positive exponent,
    /// and the fixed-point power otherwise. Positive bases use <see cref="Log2(Fixed64)"/> and <see cref="Pow2(Fixed64)"/>.
    /// </returns>
    /// <exception cref="DivideByZeroException"><paramref name="b"/> is zero and <paramref name="exp"/> is negative.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="b"/> is negative and <paramref name="exp"/> is nonzero.</exception>
    public static Fixed64 Pow(Fixed64 b, Fixed64 exp)
    {
        if (b == Fixed64.One)
            return Fixed64.One;

        if (exp.m_rawValue == 0)
            return Fixed64.One;

        if (b.m_rawValue == 0)
        {
            if (exp.m_rawValue < 0)
                throw new DivideByZeroException("Cannot raise 0 to a negative power.");

            return Fixed64.Zero;
        }

        Fixed64 log2 = Log2(b);  // Calculate logarithm base 2
        return Pow2(exp * log2);  // Raise 2 to the power of log2 result
    }

    /// <summary>
    /// Raises two to a fixed-point power.
    /// </summary>
    /// <param name="x">The exponent.</param>
    /// <returns>The approximate power. Exponents at least 31 return <see cref="Fixed64.MaxValue"/> and exponents at most −32 return <see cref="Fixed64.MinIncrement"/>.</returns>
    public static Fixed64 Pow2(Fixed64 x)
    {
        if (x.m_rawValue == 0)
            return Fixed64.One;

        bool neg = x.m_rawValue < 0;
        if (neg)
            x = -x;

        if (x == Fixed64.One)
            return neg ? Fixed64.One / Fixed64.Two : Fixed64.Two;

        int integerPart = (int)(x.m_rawValue >> SHIFT_AMOUNT_I);
        long fractionalRaw = x.m_rawValue & MAX_SHIFTED_AMOUNT_UI;

        if (neg)
        {
            if (integerPart >= SHIFT_AMOUNT_I)
                return Fixed64.MinIncrement;

            Fixed64 result = Pow2Fractional(fractionalRaw, s_pow2NegativeFractionLookup);
            return Fixed64.FromRaw(ShiftRightRounded(result.m_rawValue, integerPart));
        }

        if (integerPart >= 31)
            return Fixed64.MaxValue;

        Fixed64 positiveResult = Pow2Fractional(fractionalRaw, s_pow2PositiveFractionLookup);
        long shifted = positiveResult.m_rawValue << integerPart;

        return Fixed64.FromRaw(shifted);
    }

    /// <summary>
    /// Computes the base-2 logarithm.
    /// </summary>
    /// <param name="x">The positive value whose logarithm is computed.</param>
    /// <returns>The approximate base-2 logarithm of <paramref name="x"/>.</returns>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="x"/> is zero or negative.</exception>
    /// <remarks>
    /// This implementation is based on Clay. S. Turner's fast binary logarithm algorithm 
    /// (C. S. Turner,  "A Fast Binary Logarithm Algorithm", IEEE Signal Processing Mag., pp. 124,140, Sep. 2010.)
    /// </remarks>
    public static Fixed64 Log2(Fixed64 x)
    {
        if (x.m_rawValue <= 0)
            throw new ArgumentOutOfRangeException(nameof(x), "Cannot compute logarithm of non-positive number.");

        long b = 1U << (SHIFT_AMOUNT_I - 1);  // Initial value for binary logarithm
        long rawX = x.m_rawValue;
        int shift = FloorLog2((ulong)rawX) - SHIFT_AMOUNT_I;
        long y = (long)shift << SHIFT_AMOUNT_I;

        if (shift > 0)
            rawX >>= shift;
        else if (shift < 0)
            rawX <<= -shift;

        Fixed64 z = Fixed64.FromRaw(rawX);  // Remaining fraction

        for (int i = 0; i < SHIFT_AMOUNT_I; i++)
        {
            z = FastMul(z, z);
            if (z.m_rawValue >= (ONE_L << 1))
            {
                z = Fixed64.FromRaw(z.m_rawValue >> 1);
                y += b;
            }
            b >>= 1;
        }

        return Fixed64.FromRaw(y);
    }

    /// <summary>
    /// Computes the natural logarithm.
    /// </summary>
    /// <param name="x">The positive value whose logarithm is computed.</param>
    /// <returns>The approximate natural logarithm of <paramref name="x"/>.</returns>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="x"/> is zero or negative.</exception>
    public static Fixed64 Ln(Fixed64 x)
    {
        if (x.m_rawValue <= 0)
            throw new ArgumentOutOfRangeException(nameof(x), "Cannot compute logarithm of non-positive number.");

        return FastMul(Log2(x), Fixed64.Ln2);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static Fixed64 Pow2Fractional(long fractionalRaw, long[] lookup)
    {
        Fixed64 result = Fixed64.One;
        long mask = 1L << (SHIFT_AMOUNT_I - 1);

        for (int i = 0; i < SHIFT_AMOUNT_I; i++)
        {
            if ((fractionalRaw & mask) != 0)
                result = FastMul(result, Fixed64.FromRaw(lookup[i]));

            mask >>= 1;
        }

        return result;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static long ShiftRightRounded(long value, int shift)
    {
        if (shift == 0)
            return value;

        long half = 1L << (shift - 1);
        return (value + half) >> shift;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int FloorLog2(ulong value)
    {
        int result = 0;

        if (value >= 1UL << 32)
        {
            value >>= 32;
            result = 32;
        }

        if (value >= 1UL << 16)
        {
            value >>= 16;
            result += 16;
        }

        if (value >= 1UL << 8)
        {
            value >>= 8;
            result += 8;
        }

        if (value >= 1UL << 4)
        {
            value >>= 4;
            result += 4;
        }

        if (value >= 1UL << 2)
        {
            value >>= 2;
            result += 2;
        }

        if (value >= 1UL << 1)
            result++;

        return result;
    }

    /// <summary>
    /// Returns the square root of a specified fixed-point number.
    /// </summary>
    /// <param name="x">The nonnegative radicand.</param>
    /// <returns>The nonnegative fixed-point square root.</returns>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="x"/> is negative.</exception>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Fixed64 Sqrt(Fixed64 x)
    {
        if (x.m_rawValue < 0)
            throw new ArgumentOutOfRangeException(nameof(x), "Cannot compute square root of a negative number.");

        ulong num = (ulong)x.m_rawValue;
        if (num == 0UL)
            return Fixed64.Zero;

        // Keep the radicand below 2^63 so even the first estimate can be
        // squared in a ulong. Below one half we can scale it in full.
        bool extend = num > int.MaxValue;
        ulong value = extend ? num : num << SHIFT_AMOUNT_I;

        // Take the first Newton step from a nearby power of two so the
        // division is a shift. The average is at least the floor root and
        // less than 1.5 times the starting power, which is at most 2^31.
        int shift = (FloorLog2(value) + 1) >> 1;
        ulong root = ((1UL << shift) + (value >> shift)) >> 1;

        // Estimates decrease to the floor root. Testing the square avoids
        // one final division and stops before a possible two-value cycle.
        while (root * root > value)
            root = (root + value / root) >> 1;

        ulong remainder = value - root * root;
        if (extend)
            ExtendSquareRoot(ref root, ref remainder);

        // Preserve the fixed-point rounding threshold, including ties.
        if (remainder > root + (root >> 1))
            ++root;

        return Fixed64.FromRaw((long)root);
    }

    /// <summary>
    /// Recovers the low 16 root bits without forming a 96-bit radicand.
    /// The incoming floor root exceeds 2^15 and its remainder is at most twice the root.
    /// </summary>
    private static void ExtendSquareRoot(ref ulong root, ref ulong remainder)
    {
        const int halfShift = SHIFT_AMOUNT_I / 2;
        if (remainder == 0)
        {
            root <<= halfShift;
            return;
        }

        if (remainder > uint.MaxValue)
        {
            // Shift the starting root by half a unit so the scaled remainder fits.
            // Keep the original half-unit subtraction for bit-exact large roots.
            remainder = ((remainder - root) << SHIFT_AMOUNT_I) - (ulong)Fixed64.Half.m_rawValue;
            root = (root << halfShift) + (1UL << (halfShift - 1));
        }
        else
        {
            remainder <<= SHIFT_AMOUNT_I;
            root <<= halfShift;
        }

        // Solve 2 * root * tail + tail² <= remainder. Ignoring tail²
        // overshoots by at most one since tail <= 2^16 and twiceRoot > 2^32.
        ulong twiceRoot = root << 1;
        ulong tail = remainder / twiceRoot;
        long error = (long)(remainder - twiceRoot * tail) - (long)(tail * tail);
        root += tail;
        if (error < 0)
        {
            --root;
            error += (long)((root << 1) + 1);
        }

        remainder = (ulong)error;
    }

    /// <summary>
    /// Converts a value in radians to degrees.
    /// </summary>
    /// <param name="rad">The angle in radians.</param>
    /// <returns>The equivalent angle in degrees, saturated at the representable endpoints.</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Fixed64 RadToDeg(Fixed64 rad) =>
        Fixed64.MultiplyDivide(rad, Fixed64.OneEighty, Fixed64.Pi, out _);

    /// <summary>
    /// Converts a value in degrees to radians.
    /// </summary>
    /// <param name="deg">The angle in degrees.</param>
    /// <returns>The equivalent angle in radians.</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Fixed64 DegToRad(Fixed64 deg) =>
        Fixed64.MultiplyDivide(deg, Fixed64.Pi, Fixed64.OneEighty, out _);

    /// <summary>
    /// Computes the sine of a given angle in radians using complementary
    /// reduced-range polynomial approximations.
    /// </summary>
    /// <param name="x">The angle in radians.</param>
    /// <returns>The sine of the given angle, in fixed-point format.</returns>
    /// <remarks>
    /// The input is normalized to [-π, π], reflected into [0, π/2], and
    /// evaluated as sine on [0, π/4] or cosine on [0, π/4]. Exact quadrant
    /// anchors remain exact without introducing a discontinuity beside them.
    /// </remarks>
    public static Fixed64 Sin(Fixed64 x)
    {
        // Check for special cases
        if (x == Fixed64.Zero) return Fixed64.Zero;   // sin(0) = 0
        if (x == Fixed64.HalfPi) return Fixed64.One;         // sin(π/2) = 1
        if (x == -Fixed64.HalfPi) return -Fixed64.One;       // sin(-π/2) = -1
        if (x == Fixed64.Pi) return Fixed64.Zero;             // sin(π) = 0
        if (x == -Fixed64.Pi) return Fixed64.Zero;            // sin(-π) = 0
        if (x == Fixed64.TwoPi || x == -Fixed64.TwoPi) return Fixed64.Zero;  // sin(2π) = 0

        // Normalize x to [-π, π]
        x %= Fixed64.TwoPi;
        if (x < -Fixed64.Pi)
            x += Fixed64.TwoPi;
        else if (x > Fixed64.Pi)
            x -= Fixed64.TwoPi;

        bool flip = false;
        if (x < Fixed64.Zero)
        {
            x = -x;
            flip = true;
        }

        if (x > Fixed64.HalfPi)
            x = Fixed64.Pi - x;

        Fixed64 result = SinReduced(x);

        return flip ? -result : result;
    }

    /// <summary>
    /// Computes the cosine of a given angle in radians using a sine-based identity transformation.
    /// </summary>
    /// <param name="x">The angle in radians.</param>
    /// <returns>The cosine of the given angle, in fixed-point format.</returns>
    /// <remarks>
    /// - Instead of directly approximating cosine, this function derives <c>cos(x)</c> using 
    ///   the identity <c>cos(x) = sin(x + π/2)</c>.
    /// - The underlying sine function uses complementary reduced-range
    ///   sine and cosine polynomials so quadrant anchors remain continuous.
    /// - The function automatically normalizes input values to the range [-π, π] for stability.
    /// </remarks>
    public static Fixed64 Cos(Fixed64 x)
    {
        long xl = x.m_rawValue;
        long rawAngle = xl + (xl > 0 ? -Fixed64.Pi.m_rawValue - Fixed64.HalfPi.m_rawValue : Fixed64.HalfPi.m_rawValue);
        return Sin(Fixed64.FromRaw(rawAngle));
    }

    /// <summary>
    /// Calculates the hypotenuse of a right triangle given sides a and b using the Pythagorean theorem: sqrt(a^2 + b^2).
    /// </summary>
    /// <param name="a">The length of side a.</param>
    /// <param name="b">The length of side b.</param>
    /// <returns>The length of the hypotenuse.</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Fixed64 GetHypotenuse(Fixed64 a, Fixed64 b)
    {
        Fixed64 squareSum = a * a + b * b;
        return squareSum == Fixed64.MaxValue
            ? GetScaledMagnitude(a, b, Fixed64.Zero, Fixed64.Zero)
            : Sqrt(squareSum);
    }

    internal static Fixed64 GetScaledMagnitude(Fixed64 x, Fixed64 y, Fixed64 z, Fixed64 w)
    {
        x = Abs(x);
        y = Abs(y);
        z = Abs(z);
        w = Abs(w);
        Fixed64 scale = Max(Max(x, y), Max(z, w));
        if (scale == Fixed64.Zero)
            return Fixed64.Zero;

        x /= scale;
        y /= scale;
        z /= scale;
        w /= scale;
        return scale * Sqrt(x * x + y * y + z * z + w * w);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static bool TryGetScaledMagnitude(
        Fixed64 x,
        Fixed64 y,
        Fixed64 z,
        Fixed64 w,
        out Fixed64 magnitude)
    {
        if (!Fixed64.IsMagnitudeRepresentable(x, y, z, w))
        {
            magnitude = Fixed64.MaxValue;
            return false;
        }

        magnitude = GetScaledMagnitude(x, y, z, w);
        return true;
    }

    /// <summary>
    /// Computes the nonnegative cosine magnitude corresponding to a sine.
    /// </summary>
    /// <remarks>
    /// The sine alone is compatible with either cosine sign. Choose the sign according to the angle's quadrant.
    /// </remarks>
    /// <param name="sin">The sine of the angle. Must be in the range [-1, 1].</param>
    /// <returns>The nonnegative square root of (1 - sin²).</returns>
    /// <exception cref="ArgumentOutOfRangeException">The sine is outside [−1, 1].</exception>
    public static Fixed64 SinToCos(Fixed64 sin) => Sqrt(Fixed64.One - sin * sin);

    /// <summary>
    /// Computes the tangent of an angle.
    /// </summary>
    /// <param name="x">The angle in radians.</param>
    /// <returns>The ratio of the reduced-angle sine and cosine approximations, saturated when the quotient exceeds the representable range.</returns>
    /// <remarks>
    /// The angle is reduced modulo <see cref="Fixed64.Pi"/>. Results near odd multiples of π/2 are sensitive to fixed-point rounding.
    /// </remarks>
    /// <exception cref="DivideByZeroException">The reduced-angle cosine is zero.</exception>
    public static Fixed64 Tan(Fixed64 x)
    {
        // Check for special cases
        if (x == Fixed64.Zero) return Fixed64.Zero;
        if (x == Fixed64.PiOver4) return Fixed64.One;
        if (x == -Fixed64.PiOver4) return -Fixed64.One;

        // Normalize x to [-π/2, π/2]
        x %= Fixed64.Pi;
        if (x < -Fixed64.HalfPi)
            x += Fixed64.Pi;
        else if (x > Fixed64.HalfPi)
            x -= Fixed64.Pi;

        bool flip = x < Fixed64.Zero;
        if (flip)
            x = -x;

        Fixed64 sin = SinReduced(x);
        Fixed64 cos = SinReduced(Fixed64.HalfPi - x);
        Fixed64 result = sin / cos;

        return flip ? -result : result;
    }

    /// <summary>
    /// Computes sine on [0, π/2] using complementary approximations on [0, π/4].
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static Fixed64 SinReduced(Fixed64 x)
    {
        if (x > Fixed64.PiOver4)
            return CosReduced(Fixed64.HalfPi - x);

        Fixed64 x2 = x * x;
        Fixed64 x4 = x2 * x2;

        return x * (Fixed64.One
            - x2 * Fixed64.SinCoeff3
            + x4 * Fixed64.SinCoeff5
            - x4 * x2 * Fixed64.SinCoeff7);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static Fixed64 CosReduced(Fixed64 x)
    {
        Fixed64 x2 = x * x;
        return Fixed64.One - x2 * (
            Fixed64.CosCoeff2 - x2 * (
                Fixed64.CosCoeff4 - x2 * (
                    Fixed64.CosCoeff6 - x2 * (
                        Fixed64.CosCoeff8))));
    }

    /// <summary>
    /// Computes the principal arcsine.
    /// </summary>
    /// <param name="x">The input value (sine) whose arcsine is to be computed. Should be in the range [-1, 1].</param>
    /// <returns>The arcsine in radians, in the interval [−π/2, π/2].</returns>
    /// <exception cref="ArithmeticException"><paramref name="x"/> is outside [−1, 1].</exception>
    public static Fixed64 Asin(Fixed64 x)
    {
        // Ensure x is within the domain [-1, 1]
        if (x < -Fixed64.One || x > Fixed64.One)
            throw new ArithmeticException("Input out of domain for Asin: " + x);

        // Handle boundary cases for -1 and 1
        if (x == Fixed64.One) return Fixed64.HalfPi;  // asin(1) = π/2
        if (x == -Fixed64.One) return -Fixed64.HalfPi;  // asin(-1) = -π/2

        // Special case handling for asin(0.5) -> π/6 and asin(-0.5) -> -π/6
        if (x == Fixed64.Half) return Fixed64.PiOver6;
        if (x == -Fixed64.Half) return -Fixed64.PiOver6;

        // For values close to 0, use a Padé approximation for better precision
        if (x.Abs() < Fixed64.Half)
        {
            // Padé approximation of asin(x) for |x| < 0.5
            Fixed64 xSquared = x * x;
            Fixed64 numerator = x * (Fixed64.One + (xSquared * (Fixed64.PadeA1 + (xSquared * Fixed64.PadeA2))));
            return numerator;
        }

        return x > Fixed64.Zero
            ? Fixed64.HalfPi - Acos(x)
            : -Fixed64.HalfPi + Acos(-x);
    }

    /// <summary>
    /// Computes the principal arccosine.
    /// </summary>
    /// <param name="x">The input value whose arccosine is to be computed. Should be in the range [-1, 1].</param>
    /// <returns>The arccosine in radians, in the interval [0, π].</returns>
    /// <exception cref="ArithmeticException"><paramref name="x"/> is outside [−1, 1].</exception>
    public static Fixed64 Acos(Fixed64 x)
    {
        if (Abs(x) > Fixed64.One)
            throw new ArithmeticException("Input out of domain for Acos: " + x);

        // For values near 1 or -1, the result is directly known.
        if (x == Fixed64.One) return Fixed64.Zero;      // acos(1) = 0
        if (x == -Fixed64.One) return Fixed64.Pi;       // acos(-1) = π
        if (x == Fixed64.Zero) return Fixed64.HalfPi;  // acos(0) = π/2

        // Compute using the relationship acos(x) = atan(sqrt(1 - x^2) / x) + π/2 when x is negative
        var sqrtTerm = Sqrt(Fixed64.One - x * x);   // sqrt(1 - x^2)
        var atanTerm = Atan(sqrtTerm / x);

        return x < Fixed64.Zero
                ? atanTerm + Fixed64.Pi   // acos(-x) = atan(...) + π
                : atanTerm;               // Otherwise, return just atan(sqrt(...))
    }

    /// <summary>
    /// Computes the principal arctangent.
    /// </summary>
    /// <param name="z">The tangent of the angle.</param>
    /// <returns>The approximate arctangent in radians, in the interval [−π/2, π/2].</returns>
    public static Fixed64 Atan(Fixed64 z)
    {
        if (z == Fixed64.Zero) return Fixed64.Zero;
        if (z == Fixed64.One) return Fixed64.PiOver4;
        if (z == -Fixed64.One) return -Fixed64.PiOver4;

        bool neg = z < Fixed64.Zero;
        if (neg) z = -z;


        Fixed64 adjustedResult;
        // Adjust series for z > 1 using the identity atan(z) = π/2 - atan(1/z)
        if (z > Fixed64.One)
            adjustedResult = Fixed64.HalfPi - Atan(Fixed64.One / z);
        // For z in (0.5, 1], use a transformation to improve convergence: atan(z) = π/4 - atan((1 - z) / (1 + z))
        else if (z > Fixed64.Half)
        {

            Fixed64 transformedZ = (Fixed64.One - z) / (Fixed64.One + z);
            adjustedResult = Fixed64.PiOver4 - Atan(transformedZ);
        }
        // For z in (0, 0.5], use the standard Taylor series expansion around 0 for better precision on small values.
        else
        {
            Fixed64 zSq = z * z;

            Fixed64 result = z;
            Fixed64 term = z;
            int sign = -1;

            for (int i = 3; i < 15; i += 2)
            {
                term *= zSq;
                Fixed64 nextTerm = term / i;
                if (nextTerm.Abs() < Fixed64.Epsilon)
                    break;

                result += nextTerm * sign;
                sign = -sign;
            }

            adjustedResult = result;
        }

        return neg ? -adjustedResult : adjustedResult;
    }

    /// <summary>
    /// Computes the angle of a 2D point from the positive X axis.
    /// </summary>
    /// <remarks>
    /// Uses a fixed-point arithmetic approximation for the arc tangent function, which is more efficient than using floating-point arithmetic, 
    /// especially on systems where floating-point operations are expensive.
    /// </remarks>
    /// <param name="y">The y-coordinate of the point to which the angle is measured.</param>
    /// <param name="x">The x-coordinate of the point to which the angle is measured.</param>
    /// <returns>The angle in radians in the interval [−π, π], with positive angles toward positive Y. The origin returns zero.</returns>
    public static Fixed64 Atan2(Fixed64 y, Fixed64 x)
    {
        if (x == Fixed64.Zero)
        {
            if (y > Fixed64.Zero)
                return Fixed64.HalfPi;
            if (y == Fixed64.Zero)
                return Fixed64.Zero;
            return -Fixed64.HalfPi;
        }

        Fixed64 atan = Atan(y / x);

        // Adjust based on the quadrant
        if (x < Fixed64.Zero)
        {
            if (y >= Fixed64.Zero)
            {
                // Second quadrant
                return atan + Fixed64.Pi;
            }
            else
            {
                // Third quadrant
                return atan - Fixed64.Pi;
            }
        }

        // First or fourth quadrant
        return atan;
    }

    #endregion
}
