using System.Numerics;
using Xunit;

namespace FixedMathSharp.Tests;

public sealed class Fixed64RawRatioTests
{
    [Theory]
    [InlineData(-1, 0, true)]
    [InlineData(0, 0, true)]
    [InlineData(0, 1, false)]
    [InlineData(1, 0, false)]
    public void NegativeLimit_ShouldRoundBeforeCheckingRange(int delta, long parityOffset, bool fits)
    {
        // D = 2^66 - 2. At the tie, N = (2^63 + 1/2) D = 2^129 + 2^64 - 1.
        ulong[] denominator = { ulong.MaxValue - 1, 3 };
        ulong[] numerator = { unchecked((ulong)(delta - 1)), delta > 0 ? 1UL : 0UL, 2 };

        Assert.Equal(fits, Fixed64.TryGetSignedRawRatio(numerator, denominator, true, out var result, parityOffset));
        Assert.Equal(fits ? Fixed64.MinValue : Fixed64.Zero, result);
        Assert.False(Fixed64.TryGetSignedRawRatio(numerator, denominator, false, out var positive));
        Assert.Equal(Fixed64.Zero, positive);
    }

    [Fact]
    public void NegativeLimit_ShouldRejectAnActualQuotientBitBeyondTheWord()
    {
        // Reject 2^64 before dividing by either a single-word or a multi-word divisor.
        Assert.False(Fixed64.TryGetSignedRawRatio(new ulong[] { 0, 1 }, new ulong[] { 1 }, true, out var result));
        Assert.Equal(Fixed64.Zero, result);
        Assert.False(Fixed64.TryGetSignedRawRatio(new ulong[] { 0, 1, 1 }, new ulong[] { 1, 1 }, true, out result));
        Assert.Equal(Fixed64.Zero, result);
        Assert.False(Fixed64.TryGetSignedRawRatio(new ulong[] { 0, 2 }, new ulong[] { 1 }, true, out result));
        Assert.Equal(Fixed64.Zero, result);
    }

    [Fact]
    public void ThreeWordRawRatio_ShouldMatchExactIntegerRoundingAcrossItsSignedDomain()
    {
        BigInteger[] values = { 0, 1, -1, 5, -5, 7, -7, long.MaxValue, long.MinValue,
            BigInteger.One << 64, -(BigInteger.One << 64),
            (BigInteger.One << 64) + 1, (BigInteger.One << 128) + 3,
            15 * (BigInteger.One << 63), 21 * (BigInteger.One << 63),
            15 * (BigInteger.One << 63) - 1, 15 * (BigInteger.One << 63) + 1,
            -(15 * (BigInteger.One << 63)), -(21 * (BigInteger.One << 63)),
            (BigInteger.One << 191) - 1, -(BigInteger.One << 191) };
        BigInteger[] divisors = { 0, 1, -1, 2, -2, 3 * (BigInteger.One << 64),
            -3 * (BigInteger.One << 64), BigInteger.One << 64,
            2 * (BigInteger.One << 64), (BigInteger)ulong.MaxValue << 64, -((BigInteger)ulong.MaxValue << 64),
            (BigInteger.One << 128) + 1, (BigInteger.One << 191) - 1, -(BigInteger.One << 191) };
        foreach (BigInteger numerator in values)
            foreach (BigInteger denominator in divisors)
            {
                BigInteger raw = 0;
                if (denominator != 0)
                {
                    raw = BigInteger.DivRem(BigInteger.Abs(numerator), BigInteger.Abs(denominator), out BigInteger remainder);
                    int half = (2 * remainder).CompareTo(BigInteger.Abs(denominator));
                    if (half > 0 || half == 0 && !raw.IsEven) raw++;
                    if (numerator.Sign != denominator.Sign) raw = -raw;
                }
                bool representable = denominator != 0 && raw >= long.MinValue && raw <= long.MaxValue;
                Assert.Equal(representable, Fixed64.TryGetSignedRawRatio(ToSigned(numerator), ToSigned(denominator), out Fixed64 actual));
                Assert.Equal(representable ? (long)raw : 0, actual.m_rawValue);
            }
    }

    private static Signed192 ToSigned(BigInteger value)
    {
        BigInteger bits = value & ((BigInteger.One << 192) - 1);
        BigInteger mask = ulong.MaxValue;
        return new Signed192((ulong)((bits >> 128) & mask), (ulong)((bits >> 64) & mask), (ulong)(bits & mask));
    }
}
