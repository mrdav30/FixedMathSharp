using System;
using FixedMathSharp.Geometry;
using Xunit;

namespace FixedMathSharp.Tests.Bounds;

public sealed class FixedOrientedBoxCapsuleSlabTests
{
    [Theory]
    [InlineData(false, -1)]
    [InlineData(false, 1)]
    [InlineData(true, -1)]
    [InlineData(true, 1)]
    public void ContactAnchors_RetainTheRepresentedCardinalCoreLength(bool alongZ, int componentOffset)
    {
        var extents = alongZ ? new Vector3d(2, 2, 1) : new Vector3d(1, 2, 2);
        var box = new FixedOrientedBox(Vector3d.Zero, FixedQuaternion.Identity, extents);
        Fixed64 component = Fixed64.One + Fixed64.FromRaw(componentOffset);
        Vector2d direction = (alongZ ? -Vector2d.Forward : -Vector2d.Right) * component;

        Assert.True(box.TryGetCenteredCapsuleSlabContact(
            Vector3d.Zero, Fixed64.Zero, direction, Fixed64.Two, Fixed64.Half, Fixed64.Two,
            out FixedContactAnchors contact));

        Vector3d axis = alongZ ? -Vector3d.Forward : -Vector3d.Right;
        Vector3d transverse = alongZ ? -Vector3d.Right : Vector3d.Forward;
        Fixed64 tiedDepth = Fixed64.FromFraction(5, 2);
        Assert.Equal(componentOffset < 0 ? axis : transverse, contact.Normal);
        Assert.Equal(componentOffset < 0 ? tiedDepth - Fixed64.MinIncrement : tiedDepth, contact.Depth);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ContactAnchors_ClampOnlyTheOverflowingCardinalWinner(bool halfRawOverflow)
    {
        var extents = new Vector3d(Fixed64.MaxValue - Fixed64.One, Fixed64.MaxValue, Fixed64.MaxValue);
        var box = new FixedOrientedBox(Vector3d.Zero, FixedQuaternion.Identity, extents);
        Fixed64 coreLength = halfRawOverflow ? Fixed64.MinIncrement : Fixed64.Zero;

        Assert.True(box.TryGetCenteredCapsuleSlabContact(
            Vector3d.Zero, Fixed64.Zero, Vector2d.Right, coreLength, Fixed64.One, Fixed64.One,
            out FixedContactAnchors contact));

        Assert.Equal(Vector3d.Right, contact.Normal);
        Assert.Equal(Fixed64.MaxValue, contact.Depth);
        Assert.Equal(halfRawOverflow, contact.DepthIsClamped);
    }

    [Theory]
    [InlineData(-1)]
    [InlineData(1)]
    public void ContactAnchors_OrientTheCardinalWinnerTowardTheSlab(int side)
    {
        var box = new FixedOrientedBox(Vector3d.Zero, FixedQuaternion.Identity, new Vector3d(1, 2, 2));
        Vector3d normal = Vector3d.Right * (Fixed64)side;
        Vector2d direction = -Vector2d.Right * (Fixed64)side;

        Assert.True(box.TryGetCenteredCapsuleSlabContact(
            normal * Fixed64.Half, Fixed64.Zero, direction, Fixed64.One, Fixed64.Half, Fixed64.One,
            out FixedContactAnchors contact));

        Assert.Equal(normal, contact.Normal);
        Assert.Equal(Fixed64.FromFraction(3, 2), contact.Depth);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ContactAnchors_CompareCardinalVerticalReachAcrossScalarLimits(bool separated)
    {
        var boxCenter = new Vector3d(Fixed64.Zero, separated ? Fixed64.MinValue : -Fixed64.MaxValue, Fixed64.Zero);
        var slabCenter = new Vector3d(Fixed64.Zero, Fixed64.MaxValue, Fixed64.Zero);
        var extents = new Vector3d(Fixed64.One, Fixed64.MaxValue, Fixed64.One);
        var box = new FixedOrientedBox(boxCenter, FixedQuaternion.Identity, extents);

        Assert.Equal(!separated, box.TryGetCenteredCapsuleSlabContact(
            slabCenter, Fixed64.Zero, Vector2d.Forward, Fixed64.Zero, Fixed64.Half, Fixed64.MaxValue,
            out FixedContactAnchors contact));
        if (!separated)
        {
            Assert.Equal(Fixed64.Zero, contact.Depth);
            Assert.Equal(Vector3d.Up, contact.Normal);
            Assert.False(contact.DepthIsClamped);
        }
    }

    [Theory]
    [InlineData(0, false, false)]
    [InlineData(1, false, true)]
    [InlineData(0, true, false)]
    [InlineData(1, true, true)]
    public void ContactAnchors_OrderPlanarAndVerticalDepthsWithinOneRawBin(
        int offset, bool outsideFootprint, bool planarWins)
    {
        var box = new FixedOrientedBox(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One * Fixed64.Half);
        Fixed64 displacement = outsideFootprint ? Fixed64.FromFraction(3, 4) : Fixed64.Zero;
        var center = new Vector3d(displacement + Fixed64.FromRaw(offset), displacement, Fixed64.Zero);

        Assert.True(box.TryGetCenteredCapsuleSlabContact(
            center, Fixed64.Zero, Vector2d.Right, Fixed64.MinIncrement, Fixed64.Half, Fixed64.Half,
            out FixedContactAnchors contact));

        // The planar depth differs from the vertical depth by half a raw unit.
        Assert.Equal(Fixed64.One - displacement, contact.Depth);
        Assert.Equal(planarWins ? Vector3d.Right : Vector3d.Up, contact.Normal);
    }

    [Fact]
    public void ContactAnchors_SelectTheShallowerPlanarAxisWithinOneRawBin()
    {
        var box = new FixedOrientedBox(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One * Fixed64.Half);

        Assert.True(box.TryGetCenteredCapsuleSlabContact(
            Vector3d.Zero, Fixed64.Zero, Vector2d.Forward, Fixed64.MinIncrement, Fixed64.Half, Fixed64.One,
            out FixedContactAnchors contact));

        // The axial depth rounds to one, but its exact depth is half a raw
        // unit greater than the later planar normal's depth.
        Assert.Equal(Fixed64.One, contact.Depth);
        Assert.Equal(Vector3d.Right, contact.Normal);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ContactAnchors_SelectTheShallowerTiltedAxisWithinOneRawBin(bool hasRadius)
    {
        var tilt = FixedQuaternion.FromEulerAnglesInDegrees((Fixed64)15, Fixed64.Zero, Fixed64.Zero);
        Fixed64 raw = Fixed64.MinIncrement;
        var box = new FixedOrientedBox(Vector3d.Zero, tilt, new Vector3d(raw, Fixed64.FromRaw(hasRadius ? 16 : 4), raw));
        Vector3d center = hasRadius ? Vector3d.Zero : new(Fixed64.Zero, Fixed64.FromRaw(2), Fixed64.Zero);
        Fixed64 radius = hasRadius ? Fixed64.FromRaw(8) : Fixed64.Zero;

        Assert.True(box.TryGetCenteredCapsuleSlabContact(
            center, Fixed64.Zero, Vector2d.Right, Fixed64.Zero, radius, raw, out FixedContactAnchors contact));

        // The tilted local Z axis has less exact depth than the nearest planar
        // candidate in the same rounded bin, even when the radius vanishes.
        Assert.Equal(Fixed64.FromRaw(hasRadius ? 9 : 1), contact.Depth);
        Assert.Equal(Fixed64.Zero, contact.Normal.X);
        Assert.NotEqual(Fixed64.Zero, contact.Normal.Y);
    }

    [Theory]
    [InlineData(false, -1)]
    [InlineData(false, 1)]
    [InlineData(true, -1)]
    [InlineData(true, 1)]
    public void ContactAnchors_KeepTheDepthBeyondEachFootprintEdge(bool alongZ, int sign)
    {
        var box = new FixedOrientedBox(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One * Fixed64.Half);
        Vector3d normal = (alongZ ? Vector3d.Forward : Vector3d.Right) * (Fixed64)sign;

        Assert.True(box.TryGetCenteredCapsuleSlabContact(
            normal * Fixed64.FromFraction(3, 4), Fixed64.Zero, Vector2d.Forward, Fixed64.Zero,
            Fixed64.Half, Fixed64.Half, out FixedContactAnchors contact));
        Assert.Equal(normal, contact.Normal);
        Assert.Equal(Fixed64.FromFraction(1, 4), contact.Depth);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ContactAnchors_KeepTheWideContactWhenFootprintOffsetOverflows(bool alongZ)
    {
        Vector3d axis = alongZ ? Vector3d.Forward : Vector3d.Right;
        Vector3d extents = alongZ
            ? new(Fixed64.One, Fixed64.One, Fixed64.MaxValue)
            : new(Fixed64.MaxValue, Fixed64.One, Fixed64.One);
        var box = new FixedOrientedBox(axis * Fixed64.MaxValue, FixedQuaternion.Identity, extents);

        Assert.True(box.TryGetCenteredCapsuleSlabContact(
            -axis, Fixed64.Zero, Vector2d.Forward, Fixed64.Zero,
            Fixed64.Two, Fixed64.One, out FixedContactAnchors contact));
        Assert.Equal(-axis, contact.Normal);
        Assert.Equal(Fixed64.One, contact.Depth);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ContactAnchors_KeepBoxFaceAxesForANearlyCardinalCapsule(bool gapAlongZ)
    {
        var box = new FixedOrientedBox(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One);
        var direction = gapAlongZ
            ? new Vector2d(Fixed64.One, Fixed64.MinIncrement)
            : new Vector2d(Fixed64.MinIncrement, Fixed64.One);
        Vector3d face = gapAlongZ ? Vector3d.Forward : Vector3d.Right;
        Vector3d touching = face * Fixed64.FromFraction(3, 2);

        Assert.True(box.TryGetCenteredCapsuleSlabContact(
            touching, Fixed64.Zero, direction, Fixed64.Zero, Fixed64.Half, Fixed64.One,
            out FixedContactAnchors contact));
        Assert.Equal(face, contact.Normal);
        Assert.Equal(Fixed64.Zero, contact.Depth);

        // The oblique capsule axes still overlap. A box face axis detects
        // this gap, so near-cardinal directions must keep the full box pass.
        Assert.False(box.TryGetCenteredCapsuleSlabContact(
            touching + face * Fixed64.MinIncrement, Fixed64.Zero, direction, Fixed64.Zero,
            Fixed64.Half, Fixed64.One, out _));
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ContactAnchors_PreserveClosedSideTouchWithVerticalBoxAndShortCore(bool singleRawCore)
    {
        var upsideDown = new FixedQuaternion(Fixed64.One, Fixed64.Zero, Fixed64.Zero, Fixed64.Zero);
        var box = new FixedOrientedBox(Vector3d.Zero, upsideDown, Vector3d.One);
        Fixed64 length = singleRawCore ? Fixed64.MinIncrement : Fixed64.Zero;
        Vector3d touching = new(Fixed64.FromFraction(3, 2), Fixed64.Zero, Fixed64.Zero);

        Assert.True(box.TryGetCenteredCapsuleSlabContact(
            touching, Fixed64.Zero, Vector2d.Forward, length, Fixed64.Half, Fixed64.One,
            out FixedContactAnchors contact));
        Assert.Equal(Vector3d.Right, contact.Normal);
        Assert.Equal(Fixed64.Zero, contact.Depth);
        Assert.False(contact.DepthIsClamped);
        Assert.True(contact.FirstAnchor.TryGetPoint(out Vector3d boxPoint));
        Assert.True(contact.SecondAnchor.TryGetPoint(out Vector3d capsulePoint));
        Assert.Equal(Fixed64.One, boxPoint.X);
        Assert.Equal(boxPoint.X, capsulePoint.X);

        Assert.False(box.TryGetCenteredCapsuleSlabContact(
            touching + Vector3d.Right * Fixed64.MinIncrement,
            Fixed64.Zero, Vector2d.Forward, length, Fixed64.Half, Fixed64.One, out _));
    }

    [Fact]
    public void ContactAnchors_KeepTheSeparatingEndpointOfAOneRawCore()
    {
        var upsideDown = new FixedQuaternion(Fixed64.One, Fixed64.Zero, Fixed64.Zero, Fixed64.Zero);
        var box = new FixedOrientedBox(Vector3d.Zero, upsideDown, Vector3d.One);
        var center = new Vector3d(Fixed64.One + Fixed64.FromRaw(5), Fixed64.Zero,
            -Fixed64.One - Fixed64.FromRaw(8));

        // In half-raw units the closest endpoint is (10, -15) from the corner.
        // Its squared distance is 325 and the squared radius is 324.
        Assert.False(box.TryGetCenteredCapsuleSlabContact(
            center, Fixed64.Zero, Vector2d.Forward, Fixed64.MinIncrement,
            Fixed64.FromRaw(9), Fixed64.One, out _));
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ContactAnchors_KeepUpperCornersWhenLocalYProjectsOntoTheSlab(bool rotateAroundZ)
    {
        FixedQuaternion quarterTurn = rotateAroundZ
            ? new(Fixed64.Zero, Fixed64.Zero, Fixed64.One, Fixed64.One)
            : new(Fixed64.One, Fixed64.Zero, Fixed64.Zero, Fixed64.One);
        var box = new FixedOrientedBox(Vector3d.Zero, quarterTurn.Normalized, Vector3d.One);
        Fixed64 x = Fixed64.One + Fixed64.FromRaw(5);
        var center = new Vector3d(rotateAroundZ ? -x : x, Fixed64.Zero,
            Fixed64.One + Fixed64.FromRaw(8));

        // Only the projected corner on the positive local Y side sees the
        // endpoint gap. The box faces individually overlap the slab.
        Assert.False(box.TryGetCenteredCapsuleSlabContact(
            center, Fixed64.Zero, Vector2d.Forward, Fixed64.MinIncrement,
            Fixed64.FromRaw(9), Fixed64.One, out _));
    }

    [Fact]
    public void ContactAnchors_KeepWorldUpFirstOnAZeroProjectionTie()
    {
        var upsideDown = new FixedQuaternion(Fixed64.One, Fixed64.Zero, Fixed64.Zero, Fixed64.Zero);
        var box = new FixedOrientedBox(Vector3d.Zero, upsideDown, Vector3d.One);

        Assert.True(box.TryGetCenteredCapsuleSlabContact(
            Vector3d.Zero, Fixed64.Zero, Vector2d.Forward, Fixed64.Zero, Fixed64.Half, Fixed64.Half,
            out FixedContactAnchors contact));
        Assert.Equal(Vector3d.Up, contact.Normal);
        Assert.Equal(Fixed64.FromFraction(3, 2), contact.Depth);
        Assert.False(contact.DepthIsClamped);
    }

    [Fact]
    public void ContactAnchors_CenterAxialTiesAndRetainRadialSupport()
    {
        var box = new FixedOrientedBox(
            Vector3d.Zero,
            FixedQuaternion.Identity,
            Vector3d.One);

        Assert.True(box.TryGetCenteredCapsuleSlabContact(
            new Vector3d(
                Fixed64.FromFraction(5, 4),
                Fixed64.Zero,
                Fixed64.Zero),
            Fixed64.Zero,
            Vector2d.Forward,
            (Fixed64)2,
            Fixed64.Half,
            Fixed64.One,
            out FixedContactAnchors contact));

        Assert.Equal(new Vector3d(1, -1, -1), contact.FirstAnchor.LocalPoint);
        Assert.Equal(
            new Vector3d(Fixed64.Zero, -Fixed64.One, Fixed64.Zero),
            contact.SecondAnchor.LocalPoint);
        Assert.Equal(
            new Vector3d(-Fixed64.Half, Fixed64.Zero, Fixed64.Zero),
            contact.SecondAnchor.LocalDisplacement);
        Assert.Equal(Vector3d.Right, contact.Normal);
        Assert.Equal(Fixed64.FromFraction(1, 4), contact.Depth);
        Assert.False(contact.DepthIsClamped);
    }

    [Fact]
    public void ContactAnchors_LiftOddPlanarEndpointResidualInto3D()
    {
        var box = new FixedOrientedBox(
            Vector3d.Zero,
            FixedQuaternion.Identity,
            Vector3d.One);

        Assert.True(box.TryGetCenteredCapsuleSlabContact(
            new Vector3d(Fixed64.Zero, Fixed64.Zero, (Fixed64)2),
            Fixed64.Zero,
            Vector2d.Forward,
            Fixed64.Two + Fixed64.MinIncrement,
            Fixed64.Half,
            Fixed64.One,
            out FixedContactAnchors contact));
        FixedPointAnchor capsuleAnchor = contact.SecondAnchor;
        var roundedOnly = new FixedPointAnchor(
            capsuleAnchor.Origin,
            capsuleAnchor.Rotation,
            capsuleAnchor.LocalPoint,
            capsuleAnchor.LocalDisplacement);

        Assert.NotEqual(
            0,
            capsuleAnchor.CompareLocalFeature(roundedOnly));
    }

    [Fact]
    public void ContactAnchors_RejectEndpointCornerSeparation()
    {
        var box = new FixedOrientedBox(
            new Vector3d(
                Fixed64.FromFraction(3, 2),
                Fixed64.Zero,
                Fixed64.FromFraction(5, 2)),
            FixedQuaternion.Identity,
            new Vector3d(Fixed64.Half, Fixed64.Half, Fixed64.Half));

        Assert.False(box.TryGetCenteredCapsuleSlabContact(
            Vector3d.Zero,
            Fixed64.Zero,
            Vector2d.Right,
            (Fixed64)2,
            Fixed64.Half,
            Fixed64.Half,
            out FixedContactAnchors separated));
        Assert.Equal(default, separated);
    }

    [Fact]
    public void ContactAnchors_RejectVerticalAndAxialSeparation()
    {
        var box = new FixedOrientedBox(
            Vector3d.Zero,
            FixedQuaternion.Identity,
            Vector3d.One);

        Assert.False(box.TryGetCenteredCapsuleSlabContact(
            new Vector3d(Fixed64.Zero, (Fixed64)3, Fixed64.Zero),
            Fixed64.Zero,
            Vector2d.Right,
            Fixed64.Two,
            Fixed64.Half,
            Fixed64.Half,
            out _));
        Assert.False(box.TryGetCenteredCapsuleSlabContact(
            new Vector3d(Fixed64.Zero, (Fixed64)3, Fixed64.Zero),
            Fixed64.Quarter,
            Vector2d.Right,
            Fixed64.Two,
            Fixed64.Half,
            Fixed64.Half,
            out _));
        Assert.False(box.TryGetCenteredCapsuleSlabContact(
            new Vector3d((Fixed64)4, Fixed64.Zero, Fixed64.Zero),
            Fixed64.Zero,
            Vector2d.Right,
            Fixed64.Two,
            Fixed64.Half,
            Fixed64.One,
            out _));
    }

    [Fact]
    public void ContactAnchors_RejectEndpointCornerGapAfterFaceOverlap()
    {
        var box = new FixedOrientedBox(
            Vector3d.Zero,
            FixedQuaternion.Identity,
            Vector3d.One);

        Assert.False(box.TryGetCenteredCapsuleSlabContact(
            new Vector3d(
                Fixed64.FromFraction(11, 5),
                Fixed64.Zero,
                Fixed64.FromFraction(6, 5)),
            Fixed64.Zero,
            Vector2d.Right,
            Fixed64.Two,
            Fixed64.FromFraction(1, 4),
            Fixed64.One,
            out _));
    }

    [Fact]
    public void Contact_RejectsAnObliqueBoxFaceGapHiddenByWorldAxisProjections()
    {
        FixedQuaternion orientation =
            FixedQuaternion.FromEulerAnglesInDegrees(
                (Fixed64)20,
                (Fixed64)45,
                Fixed64.Zero);
        var box = new FixedOrientedBox(
            Vector3d.Zero,
            orientation,
            new Vector3d(
                Fixed64.Two,
                Fixed64.Two,
                Fixed64.FromFraction(1, 4)));
        Vector3d slabCenter = orientation * new Vector3d(
            Fixed64.Zero,
            Fixed64.Zero,
            Fixed64.Two);

        Assert.False(box.TryGetCenteredCapsuleSlabContact(
            slabCenter,
            Fixed64.Zero,
            Vector2d.Right,
            Fixed64.FromFraction(1, 10),
            Fixed64.FromFraction(1, 10),
            Fixed64.One,
            out _));
    }

    [Fact]
    public void Contact_RejectsARotatedBoxFaceGapForADegenerateCapsule()
    {
        FixedQuaternion orientation =
            FixedQuaternion.FromEulerAnglesInDegrees(
                (Fixed64)45,
                Fixed64.Zero,
                Fixed64.Zero);
        var box = new FixedOrientedBox(
            Vector3d.Zero,
            orientation,
            new Vector3d(
                Fixed64.Two,
                Fixed64.FromFraction(1, 4),
                Fixed64.Two));
        Vector3d slabCenter = orientation * new Vector3d(
            Fixed64.Zero,
            Fixed64.Two,
            Fixed64.Zero);

        Assert.False(box.TryGetCenteredCapsuleSlabContact(
            slabCenter,
            Fixed64.Zero,
            Vector2d.Right,
            Fixed64.Zero,
            Fixed64.FromFraction(1, 10),
            Fixed64.One,
            out _));
    }

    [Fact]
    public void Contact_RejectsTheSeparatingCrossAxisBetweenSkewFiniteEdges()
    {
        FixedQuaternion orientation =
            FixedQuaternion.FromEulerAnglesInDegrees(
                (Fixed64)30,
                (Fixed64)35,
                (Fixed64)10);
        var box = new FixedOrientedBox(
            Vector3d.Zero,
            orientation,
            new Vector3d(
                Fixed64.Two,
                Fixed64.FromFraction(1, 10),
                Fixed64.FromFraction(1, 10)));
        Vector3d boxEdgeDirection = orientation * Vector3d.Right;
        Vector3d separationDirection =
            Vector3d.Cross(boxEdgeDirection, Vector3d.Right).Normalized;
        Vector3d slabCenter = separationDirection * Fixed64.Half;

        Assert.False(box.TryGetCenteredCapsuleSlabContact(
            slabCenter,
            Fixed64.Zero,
            Vector2d.Right,
            (Fixed64)4,
            Fixed64.FromFraction(1, 10),
            Fixed64.FromFraction(1, 10),
            out _));
    }

    [Fact]
    public void ContactAnchors_OrientTowardNegativeVerticalSlab()
    {
        var box = new FixedOrientedBox(
            Vector3d.Zero,
            FixedQuaternion.Identity,
            Vector3d.One);

        Assert.True(box.TryGetCenteredCapsuleSlabContact(
            new Vector3d(
                Fixed64.Zero,
                -Fixed64.FromFraction(3, 2),
                Fixed64.Zero),
            Fixed64.Zero,
            Vector2d.Right,
            Fixed64.Two,
            Fixed64.Half,
            Fixed64.One,
            out FixedContactAnchors contact));

        Assert.Equal(Vector3d.Down, contact.Normal);
        Assert.Equal(Fixed64.Half, contact.Depth);
    }

    [Fact]
    public void ContactAnchors_RemainRelativeAtScalarFaceAndClampDepth()
    {
        var scalarFace = new FixedOrientedBox(
            new Vector3d(Fixed64.MaxValue, Fixed64.Zero, Fixed64.Zero),
            FixedQuaternion.Identity,
            Vector3d.One);
        Assert.True(scalarFace.TryGetCenteredCapsuleSlabContact(
            scalarFace.Center,
            Fixed64.Zero,
            Vector2d.Right,
            Fixed64.One,
            Fixed64.Half,
            Fixed64.One,
            out FixedContactAnchors boundary));
        Assert.True(boundary.Normal.MagnitudeSquared > Fixed64.Zero);

        var huge = new FixedOrientedBox(
            Vector3d.Zero,
            FixedQuaternion.Identity,
            new Vector3d(
                Fixed64.MaxValue,
                Fixed64.MaxValue,
                Fixed64.MaxValue));
        Assert.True(huge.TryGetCenteredCapsuleSlabContact(
            Vector3d.Zero,
            Fixed64.Zero,
            Vector2d.Right,
            Fixed64.MaxValue,
            Fixed64.MaxValue,
            Fixed64.MaxValue,
            out FixedContactAnchors clamped));
        Assert.Equal(Fixed64.MaxValue, clamped.Depth);
        Assert.True(clamped.DepthIsClamped);
    }

    [Fact]
    public void ContactAnchors_RejectInvalidCapsuleSlabInputs()
    {
        var box = new FixedOrientedBox(
            Vector3d.Zero,
            FixedQuaternion.Identity,
            Vector3d.One);

        Assert.Throws<ArgumentException>(() =>
            box.TryGetCenteredCapsuleSlabContact(
                Vector3d.Zero,
                Fixed64.Zero,
                Vector2d.Zero,
                Fixed64.One,
                Fixed64.One,
                Fixed64.One,
                out _));
        Assert.Throws<ArgumentOutOfRangeException>(() =>
            box.TryGetCenteredCapsuleSlabContact(
                Vector3d.Zero,
                Fixed64.Zero,
                Vector2d.Right,
                -Fixed64.One,
                Fixed64.One,
                Fixed64.One,
                out _));
        Assert.Throws<ArgumentOutOfRangeException>(() =>
            box.TryGetCenteredCapsuleSlabContact(
                Vector3d.Zero,
                Fixed64.Zero,
                Vector2d.Right,
                Fixed64.One,
                -Fixed64.One,
                Fixed64.One,
                out _));
        Assert.Throws<ArgumentOutOfRangeException>(() =>
            box.TryGetCenteredCapsuleSlabContact(
                Vector3d.Zero,
                Fixed64.Zero,
                Vector2d.Right,
                Fixed64.One,
                Fixed64.One,
                Fixed64.Zero,
                out _));
    }
}
