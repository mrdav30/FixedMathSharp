using System;
using FixedMathSharp.Geometry;
using Xunit;

namespace FixedMathSharp.Tests.Geometry;

public sealed class CapsuleSlabStrictOverlapTests
{
    [Theory]
    [InlineData(-1, true)]
    [InlineData(0, false)]
    [InlineData(1, false)]
    public void SphereResolvesBothLongRimsAndTheSeam(int rawOffset, bool expected)
    {
        // A 5/12/13 triangle in the perpendicular section, including a
        // point directly above the junction of the wall and an end disk.
        Vector3d origin = new(1_900_000_000, 0, -1_900_000_000);
        Fixed64 x = (Fixed64)7 + Fixed64.FromRaw(rawOffset);
        foreach (Vector3d offset in new[]
        {
            new Vector3d(x, (Fixed64)14, Fixed64.Zero),
            new Vector3d(-x, (Fixed64)(-14), Fixed64.Zero),
            new Vector3d(x, (Fixed64)14, (Fixed64)4)
        })
        {
            Assert.Equal(expected, WideFiniteAxisIntersection.DoesCapsuleSlabPenetrateCapsule(
                origin, Fixed64.Zero, (Fixed64)8, Fixed64.Two, Fixed64.Two,
                origin + offset, FixedQuaternion.Identity, Fixed64.Zero, (Fixed64)13));
        }
    }

    [Theory]
    [InlineData(-1, false)]
    [InlineData(0, false)]
    [InlineData(1, true)]
    public void TiltedOddLengthResolvesStraightAndRoundRims(int extraRawLength, bool expected)
    {
        // Quaternion 3:4 gives (24/25,7/25) in each tested plane. At
        // length 50 the near endpoint is exactly 5 across and 12 above the rim.
        const long fifth = (1L << 32) / 5;
        Fixed64 a = Fixed64.FromRaw(3 * fifth), b = Fixed64.FromRaw(4 * fifth);
        foreach (var (center, rotation) in new[]
        {
            (new Vector3d(31, 21, 0), new FixedQuaternion(Fixed64.Zero, Fixed64.Zero, -a, b)),
            (new Vector3d(0, 21, 35), new FixedQuaternion(a, Fixed64.Zero, Fixed64.Zero, b)),
            (new Vector3d(0, 21, -35), new FixedQuaternion(-a, Fixed64.Zero, Fixed64.Zero, b)),
        })
        {
            Assert.Equal(expected, WideFiniteAxisIntersection.DoesCapsuleSlabPenetrateCapsule(
                Vector3d.Zero, Fixed64.Zero, (Fixed64)8, Fixed64.Two, Fixed64.Two,
                center, rotation, (Fixed64)50 + Fixed64.FromRaw(extraRawLength), (Fixed64)13));
        }
    }

    [Theory]
    [InlineData(-1, false)]
    [InlineData(0, false)]
    [InlineData(1, true)]
    public void RotatedSlabPreservesOddLengthAtBothEnds(int extraRawLength, bool expected)
    {
        Fixed64 yaw = (Fixed64)7 / 10;
        // With an exact length of four, both endpoint centers can be
        // represented. A half-raw extension along the rotated axis cannot.
        Vector3d offset = new(-FixedMath.Sin(yaw) * Fixed64.Two, Fixed64.Zero,
            FixedMath.Cos(yaw) * Fixed64.Two + (Fixed64)3);
        foreach (var center in new[] { offset, -offset })
        {
            Assert.Equal(expected, WideFiniteAxisIntersection.DoesCapsuleSlabPenetrateCapsule(
                Vector3d.Zero, yaw, (Fixed64)4 + Fixed64.FromRaw(extraRawLength), Fixed64.Two, Fixed64.Two,
                center, FixedQuaternion.Identity, Fixed64.Zero, Fixed64.One));
        }
    }

    [Theory]
    [InlineData(3)]
    [InlineData(7)]
    [InlineData(11)]
    public void NativeYawDoesNotScaleTheSlabRadius(int tenths)
    {
        Fixed64 yaw = (Fixed64)tenths / 10;
        Fixed64 c = FixedMath.Cos(yaw), s = FixedMath.Sin(yaw);
        // At y=14, a sphere of radius 13 reaches 5 horizontally at the cap.
        // Strict contact at 7*(cos,sin) therefore depends on the exact norm.
        Int128 norm = (Int128)c.m_rawValue * c.m_rawValue + (Int128)s.m_rawValue * s.m_rawValue;
        Vector3d center = new((Fixed64)7 * c, (Fixed64)14, (Fixed64)7 * s);
        Assert.Equal(norm < (Int128.One << 64), WideFiniteAxisIntersection.DoesCapsuleSlabPenetrateCapsule(
            Vector3d.Zero, yaw, (Fixed64)8, Fixed64.Two, Fixed64.Two,
            center, FixedQuaternion.Identity, Fixed64.Zero, (Fixed64)13));
    }

    [Theory]
    [InlineData(-1, true)]
    [InlineData(0, false)]
    [InlineData(1, false)]
    public void DiagonalCoreCannotExtendTheStraightSpanPastTheEndDisk(int rawOffset, bool expected)
    {
        // Up maps exactly to (3/5,0,4/5). The infinite line through
        // (0,0,9) clears the nearest endpoint (0,0,4) by exactly 3.
        // It crosses the infinite extension of the straight span.
        long scale = FixedMath.Sqrt(Fixed64.Half).m_rawValue / 5;
        var rotation = new FixedQuaternion(Fixed64.FromRaw(4 * scale), Fixed64.Zero,
            Fixed64.FromRaw(-3 * scale), Fixed64.FromRaw(5 * scale));
        Vector3d center = new(Fixed64.Zero, Fixed64.Zero, (Fixed64)9 + Fixed64.FromRaw(rawOffset));
        Assert.Equal(expected, WideFiniteAxisIntersection.DoesCapsuleSlabPenetrateCapsule(
            Vector3d.Zero, Fixed64.Zero, (Fixed64)8, Fixed64.Two, Fixed64.Two,
            center, rotation, (Fixed64)50, Fixed64.One));
    }

    [Theory]
    [InlineData(-1, false)]
    [InlineData(0, false)]
    [InlineData(1, true)]
    public void ClosestRimPointCanBeInsideTheChordAwayFromItsCenter(int rawOffset, bool expected)
    {
        // Up maps to (4/5,3/5,0). At one quarter of the chord the vector
        // from the rim to the core is (-3,4,0), normal to the core.
        Fixed64 a = FixedMath.Sqrt(Fixed64.One / 5);
        var rotation = new FixedQuaternion(Fixed64.Zero, Fixed64.Zero, -a, a + a);
        Assert.Equal(expected, WideFiniteAxisIntersection.DoesCapsuleSlabPenetrateCapsule(
            Vector3d.Zero, Fixed64.Zero, (Fixed64)8, Fixed64.Two, Fixed64.Two,
            new Vector3d(-1, 9, 0), rotation, (Fixed64)20, (Fixed64)5 + Fixed64.FromRaw(rawOffset)));
    }

    [Theory]
    [InlineData(-1, false)]
    [InlineData(0, false)]
    [InlineData(1, true)]
    public void UprightOddAxisReachesCap(int extraRawLength, bool expected)
    {
        Assert.Equal(expected, WideFiniteAxisIntersection.DoesCapsuleSlabPenetrateCapsule(
            Vector3d.Zero, Fixed64.Zero, (Fixed64)8, Fixed64.Two, Fixed64.Two,
            new Vector3d(0, 4, 0), FixedQuaternion.Identity,
            Fixed64.Two + Fixed64.FromRaw(extraRawLength), Fixed64.One));
    }

    [Fact]
    public void AZeroRadiusCoreMustEnterTheInterior()
    {
        Fixed64 q = FixedMath.Sqrt(Fixed64.Half);
        FixedQuaternion across = new(Fixed64.Zero, Fixed64.Zero, -q, q);
        Assert.True(WideFiniteAxisIntersection.DoesCapsuleSlabPenetrateCapsule(
            Vector3d.Zero, Fixed64.Zero, (Fixed64)8, Fixed64.Two, Fixed64.Two,
            new Vector3d(4, 0, 0), across, (Fixed64)14, Fixed64.Zero));
        Assert.False(WideFiniteAxisIntersection.DoesCapsuleSlabPenetrateCapsule(
            Vector3d.Zero, Fixed64.Zero, (Fixed64)8, Fixed64.Two, Fixed64.Two,
            new Vector3d(4, 2, 0), across, (Fixed64)14, Fixed64.Zero));
    }

    [Theory]
    [InlineData(-1, true)]
    [InlineData(0, false)]
    [InlineData(1, false)]
    public void ALongitudinalCoreCanCrossTheWholeSlab(int rawOffset, bool expected)
    {
        Fixed64 q = FixedMath.Sqrt(Fixed64.Half);
        foreach (var direction in new[] { q, -q })
        {
            Assert.Equal(expected, WideFiniteAxisIntersection.DoesCapsuleSlabPenetrateCapsule(
                Vector3d.Zero, Fixed64.Zero, (Fixed64)8, Fixed64.Two, Fixed64.Two,
                new Vector3d((Fixed64)3 + Fixed64.FromRaw(rawOffset), Fixed64.Zero, Fixed64.Zero),
                new FixedQuaternion(direction, Fixed64.Zero, Fixed64.Zero, q), (Fixed64)20, Fixed64.One));
        }
    }
}
