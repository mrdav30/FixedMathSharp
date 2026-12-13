using FixedMathSharp.Geometry;
using Xunit;

namespace FixedMathSharp.Tests;

public sealed class CenteredConeBoxStrictOverlapTests
{
    [Theory]
    [InlineData(-1L, true)]
    [InlineData(0L, false)]
    [InlineData(1L, false)]
    public void RotatedBoxFace_DistinguishesSubRawRimOverlapFromTangency(long rawShift, bool expected)
    {
        // Quaternion components are in the exact ratio 1:2. The box's local
        // X axis is (3/5, 0, -4/5), so this center projects to 5 + 3*shift/5.
        // Its near face touches the outer cone rim when shift is zero.
        FixedQuaternion rotation = new(Fixed64.Zero, Fixed64.FromRaw(1920767767L), Fixed64.Zero,
            Fixed64.FromRaw(3841535534L));
        Vector3d center = new(3 + Fixed64.FromRaw(rawShift), Fixed64.Zero, -(Fixed64)4);
        Assert.Equal(expected, WideOrientedBox.DoesCenteredConePenetrateBox(
            Vector3d.Zero, FixedQuaternion.Identity, Fixed64.Two, Fixed64.One,
            center, rotation, new Vector3d(4, 2, 2)));
    }

    [Theory]
    [InlineData(-1L, true)]
    [InlineData(0L, false)]
    [InlineData(1L, false)]
    public void BoxFace_DistinguishesConeApexOverlapFromExactTouch(long rawShift, bool expected)
    {
        Assert.Equal(expected, WideOrientedBox.DoesCenteredConePenetrateBox(
            Vector3d.Zero, FixedQuaternion.Identity, Fixed64.Two, Fixed64.One,
            new Vector3d(Fixed64.Zero, 2 + Fixed64.FromRaw(rawShift), Fixed64.Zero),
            FixedQuaternion.Identity, Vector3d.One));
    }

    [Fact]
    public void BoxAndCone_CheckBothContainmentDirectionsAndFiniteRimMiss()
    {
        Assert.True(WideOrientedBox.DoesCenteredConePenetrateBox(
            Vector3d.Zero, FixedQuaternion.Identity, Fixed64.Two, Fixed64.One,
            Vector3d.Zero, FixedQuaternion.Identity, new Vector3d(3, 3, 3)));

        Fixed64 eighth = Fixed64.FromFraction(1, 8);
        Assert.True(WideOrientedBox.DoesCenteredConePenetrateBox(
            Vector3d.Zero, FixedQuaternion.Identity, Fixed64.Two, Fixed64.One,
            new Vector3d(Fixed64.Zero, -Fixed64.Half, Fixed64.Zero), FixedQuaternion.Identity,
            new Vector3d(eighth, eighth, eighth)));

        // Both transverse bounds overlap, but even the near corner is
        // outside the circular rim at radial distance sqrt(2 * (3/4)^2).
        Fixed64 sevenEighths = Fixed64.FromFraction(7, 8);
        Assert.False(WideOrientedBox.DoesCenteredConePenetrateBox(
            Vector3d.Zero, FixedQuaternion.Identity, Fixed64.Two, Fixed64.One,
            new Vector3d(sevenEighths, -sevenEighths, sevenEighths), FixedQuaternion.Identity,
            new Vector3d(eighth, eighth, eighth)));
    }
}
