using System.Numerics;
using FixedMathSharp.Geometry;
using Xunit;

namespace FixedMathSharp.Tests.Geometry;

public sealed class StadiumMiddleStrictOverlapTests
{
    // Equal components give exact quarter turns in the rational basis.
    private static readonly Fixed64 HalfRootTwo = Fixed64.FromRaw(3037000500L);
    private static readonly FixedQuaternion AlongX = new(Fixed64.Zero, Fixed64.Zero, -HalfRootTwo, HalfRootTwo);
    private static readonly FixedQuaternion AlongZ = new(HalfRootTwo, Fixed64.Zero, Fixed64.Zero, HalfRootTwo);

    [Theory]
    [InlineData(-1, false)]
    [InlineData(0, false)]
    [InlineData(1, true)]
    public void LongitudinalRimUsesFiniteHeightAndWidth(int offset, bool expected)
    {
        // In the transverse section the only nearest feature is a corner.
        // The cone reaches its maximum radius only on the base plane.
        foreach (bool cone in new[] { false, true })
            foreach (int sx in new[] { -1, 1 })
                foreach (int sy in new[] { -1, 1 })
                    Assert.Equal(expected, Intersects(new Vector3d(sx * 4, sy * 5, 0), AlongZ,
                        Fixed64.Two, (Fixed64)5 + Fixed64.FromRaw(offset), cone));
    }

    [Theory]
    [InlineData(-1, false)]
    [InlineData(0, false)]
    [InlineData(1, true)]
    public void ParallelCapNeedsPositiveAxialOverlap(int offset, bool expected)
    {
        Fixed64 height = (Fixed64)4 + Fixed64.FromRaw(offset);
        foreach (bool cone in new[] { false, true })
            foreach (int sign in new[] { -1, 1 })
            {
                Assert.Equal(expected, Intersects(new Vector3d(3 * sign, 0, 0), AlongX, height, Fixed64.Half, cone));
                Assert.Equal(expected, Intersects(new Vector3d(0, 3 * sign, 0),
                    FixedQuaternion.Identity, height, Fixed64.Half, cone));
            }
    }

    [Theory]
    [InlineData(-1, false)]
    [InlineData(0, false)]
    [InlineData(1, true)]
    public void TiltedDiskReachesSideInFaceInterior(int offset, bool expected)
    {
        // Up maps to (0,±7,±24)/25. The base center is at (2,0,0).
        // No rim or end cylinder can witness this first intersection.
        const long fifth = (1L << 32) / 5;
        foreach (int x in new[] { -4, -3, 3, 4 })
            foreach (bool cone in new[] { false, true })
            {
                int w = x * x == 16 ? 3 : 4;
                var rotation = new FixedQuaternion(Fixed64.FromRaw(x * fifth), Fixed64.Zero,
                    Fixed64.Zero, Fixed64.FromRaw(w * fifth));
                Assert.Equal(expected, Intersects(new Vector3d(2, w * w - x * x, 2 * x * w), rotation,
                    (Fixed64)50, Fixed64.One + Fixed64.FromRaw(offset), cone));
            }
    }

    [Theory]
    [InlineData(-1, false)]
    [InlineData(0, false)]
    [InlineData(1, true)]
    public void ObliqueBaseRimRetainsFractionalAxialReach(int offset, bool expected)
    {
        // Up maps to (24,7,0)/25. At height 50 the base center is
        // (8,-24,0) and its leftmost point is (1,0,0). One extra raw
        // unit of height moves that point by 12/25 raw into the face.
        const long fifth = (1L << 32) / 5;
        var rotation = new FixedQuaternion(Fixed64.Zero, Fixed64.Zero,
            Fixed64.FromRaw(-3 * fifth), Fixed64.FromRaw(4 * fifth));
        foreach (bool cone in new[] { false, true })
            Assert.Equal(expected, Intersects(new Vector3d(32, -17, 0), rotation,
                (Fixed64)50 + Fixed64.FromRaw(offset), (Fixed64)25, cone));
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void YawedSideUsesUnroundedNormalAtLargeTranslation(bool cone)
    {
        var origin = new Vector3d(2_000_000_000, 0, -2_000_000_000);
        Fixed64 yaw = (Fixed64)31 * Fixed64.Deg2Rad;
        Fixed64 x = FixedMath.Cos(yaw), z = FixedMath.Sin(yaw);
        BigInteger k = BigInteger.Pow(x.m_rawValue, 2) + BigInteger.Pow(z.m_rawValue, 2);
        // Axis inversion keeps the disk horizontal but exercises the
        // general frame. Both solids reach the maximum radius within Y.
        var inverted = new FixedQuaternion(Fixed64.One, Fixed64.Zero, Fixed64.Zero, Fixed64.Zero);
        foreach (int sign in new[] { -2, 2 })
            foreach (int offset in new[] { -1, 0, 1 })
            {
                Fixed64 radius = Fixed64.One + Fixed64.FromRaw(offset);
                Vector3d center = origin + new Vector3d(x, Fixed64.Zero, z) * (Fixed64)sign;
                Assert.Equal(4 * k < BigInteger.Pow(radius.m_rawValue + Fixed64.One.m_rawValue, 2),
                    WideFiniteAxisIntersection.DoesCapsuleSlabPenetrateCircularSolid(
                        origin, yaw, (Fixed64)16, Fixed64.One, Fixed64.One,
                        center, inverted, Fixed64.One, radius, cone));
            }
    }

    [Fact]
    public void YawedRimRetainsFractionalConeSectionAtTheQuadraticMinimum()
    {
        // Apex at -1 and base at +5. The largest section inside the
        // open slab approaches one third of the base radius at Y=+1.
        // At its nearest rim point the centerline is 2 sqrt(k) away.
        Fixed64 yaw = Fixed64.FromFraction(7, 10);
        Fixed64 x = FixedMath.Cos(yaw), z = FixedMath.Sin(yaw);
        BigInteger k = BigInteger.Pow(x.m_rawValue, 2) + BigInteger.Pow(z.m_rawValue, 2);
        var inverted = new FixedQuaternion(Fixed64.One, Fixed64.Zero, Fixed64.Zero, Fixed64.Zero);
        foreach (int sign in new[] { -2, 2 })
            foreach (int offset in new[] { -5, -1, 0, 1, 5 })
            {
                Fixed64 radius = (Fixed64)3 + Fixed64.FromRaw(offset);
                var center = new Vector3d(x * (Fixed64)sign, Fixed64.Two, z * (Fixed64)sign);
                Assert.Equal(36 * k < BigInteger.Pow(radius.m_rawValue + 3 * Fixed64.One.m_rawValue, 2),
                    WideFiniteAxisIntersection.DoesCapsuleSlabPenetrateCircularSolid(
                        Vector3d.Zero, yaw, (Fixed64)16, Fixed64.One, Fixed64.One,
                        center, inverted, (Fixed64)6, radius, true));
            }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void TiltedBaseMeetsBothYawedEndDisksAtFractionalCenters(bool cone)
    {
        const long fifth = (1L << 32) / 5;
        var rotation = new FixedQuaternion(Fixed64.Zero, Fixed64.Zero,
            Fixed64.FromRaw(-3 * fifth), Fixed64.FromRaw(4 * fifth));
        Fixed64 yaw = Fixed64.FromFraction(7, 10);
        var direction = new Vector3d(-FixedMath.Sin(yaw), Fixed64.Zero, FixedMath.Cos(yaw));
        foreach (int sign in new[] { -1, 1 })
            foreach (int delta in new[] { -1, 0, 1 })
            {
                // Axis (24,7,0)/25 puts the base exactly two radii along Z
                // from the nominal endpoint. One raw of length moves that end
                // by less than half a raw on each horizontal coordinate.
                var center = direction * (Fixed64)(2 * sign) + new Vector3d(24, 7, 2 * sign);
                Assert.Equal(delta > 0, WideFiniteAxisIntersection.DoesCapsuleSlabPenetrateCircularSolid(
                    Vector3d.Zero, yaw, (Fixed64)4 + Fixed64.FromRaw(delta), Fixed64.One, Fixed64.One,
                    center, rotation, (Fixed64)50, Fixed64.One, cone));
            }
    }

    [Fact]
    public void ClosedCenterAndFiniteFaceLimits()
    {
        Assert.True(Intersects(new Vector3d(1, 1, 0), AlongX, Fixed64.One, Fixed64.Quarter, false));
        Assert.False(Intersects(new Vector3d(3, 2, 0), AlongX, (Fixed64)6, Fixed64.Half, true));
        Assert.False(Intersects(new Vector3d(3, 0, 12), AlongX, (Fixed64)6, Fixed64.Half, false));
        Assert.False(Intersects(new Vector3d(2, 0, 12), FixedQuaternion.Identity,
            Fixed64.One, Fixed64.Two, true));
        Assert.True(Intersects(new Vector3d(0, 2, 0), AlongZ, Fixed64.One, Fixed64.Two, false));
    }

    private static bool Intersects(Vector3d center, FixedQuaternion rotation, Fixed64 height,
        Fixed64 radius, bool cone) =>
        WideFiniteAxisIntersection.DoesCapsuleSlabPenetrateCircularSolid(
            Vector3d.Zero, Fixed64.Zero, (Fixed64)16, Fixed64.One, Fixed64.One,
            center, rotation, height, radius, cone);
}
