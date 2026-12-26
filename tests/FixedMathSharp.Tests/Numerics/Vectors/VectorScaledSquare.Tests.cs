using System.Numerics;
using Xunit;

namespace FixedMathSharp.Tests;

public sealed class VectorScaledSquareTests
{
    [Fact]
    public void ScalingAppliesAfterSquaringEvenBelowOneRawUnit()
    {
        var unit = Fixed64.MinIncrement;
        var diagonal = new Vector2d(unit, -unit);
        Assert.Equal(0, Vector2d.CompareMagnitudeSquared(diagonal, -unit, 2));
        Assert.True(Vector2d.CompareMagnitudeSquared(diagonal, unit, 1) > 0);
        Assert.True(Vector2d.CompareMagnitudeSquared(diagonal, unit, 3) < 0);
        Assert.Equal(0, Vector2d.CompareMagnitudeSquared(Vector2d.Zero, Fixed64.MinValue, 0));
        Assert.Equal(0, Vector3d.CompareMagnitudeSquared(new(1, 2, 3), Fixed64.One, 14));
        Assert.Equal(0, Vector4d.CompareMagnitudeSquared(new(1, 2, 3, 4), Fixed64.One, 30));
    }

    [Fact]
    public void IrrationalBoundaryRemainsInclusiveWithoutAllocating()
    {
        var limit = (Fixed64)100000;
        var boundary = new Vector3d(200000, 100000, 100000);
        int comparison = -1;
        long bytes = FixedMathTestHelper.MeasureWarmedAllocations(
            () => comparison = Vector3d.CompareMagnitudeSquared(boundary, limit, 6));
        Assert.Equal(0, bytes);
        Assert.Equal(0, comparison);
        Assert.True(Vector3d.CompareMagnitudeSquared(boundary, limit + Fixed64.MinIncrement, 6) < 0);
        Assert.True(Vector3d.CompareMagnitudeSquared(boundary, limit - Fixed64.MinIncrement, 6) > 0);
    }

    [Fact]
    public void FourMinimumComponentsReachTheFirstBitBeyond128()
    {
        var min = Fixed64.MinValue;
        var vector = new Vector4d(min, min, min, min);
        Assert.Equal(0, Vector4d.CompareMagnitudeSquared(vector, min, 4));
        // Adjacent raw limits straddle 2^128 after multiplication, forcing a carry.
        var below = Fixed64.FromRaw(281474976743424L);
        Assert.True(Vector4d.CompareMagnitudeSquared(vector, below, uint.MaxValue) > 0);
        Assert.True(Vector4d.CompareMagnitudeSquared(vector, below + Fixed64.MinIncrement, uint.MaxValue) < 0);
    }

    [Fact]
    public void AllDimensionsAgreeWithUnboundedIntegerSquares()
    {
        Fixed64[] values = [Fixed64.Zero, Fixed64.MinIncrement, Fixed64.FromRaw(-12345678901),
            Fixed64.FromRaw(0x123456789abcdef), Fixed64.MinValue, Fixed64.MaxValue];
        uint[] scales = [0, 1, 2, 3, 4, 6, 1u << 31, uint.MaxValue];
        foreach (Fixed64 x in values)
            foreach (Fixed64 y in values)
            {
                var z = Fixed64.FromRaw(37);
                var w = Fixed64.FromRaw(-91);
                BigInteger planar = Square(x) + Square(y);
                BigInteger spatial = planar + Square(z);
                BigInteger four = spatial + Square(w);
                foreach (Fixed64 scalar in values)
                    foreach (uint scale in scales)
                    {
                        BigInteger limit = Square(scalar) * scale;
                        Assert.Equal(planar.CompareTo(limit), Vector2d.CompareMagnitudeSquared(new(x, y), scalar, scale));
                        Assert.Equal(spatial.CompareTo(limit), Vector3d.CompareMagnitudeSquared(new(x, y, z), scalar, scale));
                        Assert.Equal(four.CompareTo(limit), Vector4d.CompareMagnitudeSquared(new(x, y, z, w), scalar, scale));
                    }
            }

        static BigInteger Square(Fixed64 value) => (BigInteger)value.m_rawValue * value.m_rawValue;
    }
}
