//=======================================================================
// WideFiniteAxisIntersection.CapsuleSlabCircularSolid.cs
//=======================================================================
// MIT License, Copyright (c) 2024-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;

namespace FixedMathSharp.Geometry;

/// <content>Strict overlap of a finite extruded stadium with a cylinder or cone.</content>
internal static partial class WideFiniteAxisIntersection
{
    /// <summary>
    /// Uses the native planar yaw and a positive core length. Both radii and
    /// heights must be positive and the full slab height must be representable.
    /// </summary>
    internal static bool DoesCapsuleSlabPenetrateCircularSolid(
        Vector3d slabCenter, Fixed64 rotationYaw, Fixed64 length, Fixed64 radius, Fixed64 halfThickness,
        Vector3d center, FixedQuaternion rotation, Fixed64 height, Fixed64 solidRadius, bool cone)
    {
        Vector2d direction = FixedSegment2d.GetRotatedPositiveYAxis(rotationYaw);
        Fixed64 slabHeight = halfThickness + halfThickness;
        if (!cone && rotation == FixedQuaternion.Identity)
            return DoVerticalIntervalsOverlap(slabCenter.Y, halfThickness, center.Y, height)
                && DoesSlabFootprintOverlapDisk(slabCenter, direction, length, radius, center, solidRadius);

        // The two complete end cylinders and the prism between their axes
        // cover the stadium. Each end center retains L*direction/(2Q).
        if (DoesStadiumMiddlePenetrateSolid(slabCenter, direction, length, radius, halfThickness,
                center, rotation, height, solidRadius, cone, out StadiumCoordinate along))
            return true;

        // Only the external half of each end adds volume. A sphere of
        // radius H/2 + R bounds either solid. Use the L1 norm as an upper
        // bound on |direction| in the same 2Q projection as the middle.
        Signed192 diameter = WideArithmetic.AddSigned192(Signed192.Raw(height),
            WideArithmetic.Double(Signed192.Raw(solidRadius)));
        Signed192 l1 = WideArithmetic.AddSigned192(WideArithmetic.Absolute(Signed192.Raw(direction.X)),
            WideArithmetic.Absolute(Signed192.Raw(direction.Y)));
        Signed192 reach = WideArithmetic.ShiftLeftSigned192By32(
            Signed192.NarrowProven(WideArithmetic.MultiplySigned192(diameter, l1)));
        Signed192 threshold = WideArithmetic.SubtractSigned192(along.Extent, reach);
        for (int sign = -1; sign <= 1; sign += 2)
        {
            Signed192 projection = sign < 0 ? WideArithmetic.Negate(along.Center) : along.Center;
            if (WideArithmetic.SubtractSigned192(projection, threshold).Sign <= 0)
                continue;
            var end = new HorizontalOffset(direction, sign < 0 ? -length : length);
            if (cone
                ? DoesCylinderPenetrateCone(slabCenter, FixedQuaternion.Identity, slabHeight, radius,
                    center, rotation, height, solidRadius, end)
                : DoCylindersPenetrate(slabCenter, FixedQuaternion.Identity, slabHeight, radius,
                    center, rotation, height, solidRadius, end))
                return true;
        }
        return false;
    }

    // An optional translation of the vertical cylinder. Its unit basis leaves
    // room for the 2Q denominator within the existing two-rotation bounds.
    // Project before narrowing. A full center difference (<2^65), normalized
    // basis (<2^66), and 2Q scale still use fewer than 166 signed bits.
    private readonly struct HorizontalOffset
    {
        private readonly Signed192 _x, _z;

        internal HorizontalOffset(Vector2d axis, Fixed64 length)
            : this(Fixed64.GetExactRawProduct(axis.X, length), Fixed64.GetExactRawProduct(axis.Y, length)) { }

        private HorizontalOffset(Signed192 x, Signed192 z) => (_x, _z) = (x, z);

        internal bool IsZero => _x.IsZero && _z.IsZero;

        internal HorizontalOffset Reversed => new(WideArithmetic.Negate(_x), WideArithmetic.Negate(_z));

        internal static Signed192 Scale(Signed192 value) =>
            Signed192.NarrowProven(WideArithmetic.MultiplySigned192(value, Signed192.Raw(Fixed64.Two)));

        internal void Translate(in WideRationalBasis3d basis, ref Signed192 x, ref Signed192 y, ref Signed192 z)
        {
            x = WideArithmetic.AddSigned192(Scale(x), Project(basis.Xx, basis.Xz));
            y = WideArithmetic.AddSigned192(Scale(y), Project(basis.Yx, basis.Yz));
            z = WideArithmetic.AddSigned192(Scale(z), Project(basis.Zx, basis.Zz));
        }

        private Signed192 Project(Signed192 x, Signed192 z) =>
            Signed192.NarrowProven(WideArithmetic.AddSigned320(
                WideArithmetic.MultiplySigned192(x, _x), WideArithmetic.MultiplySigned192(z, _z)));

        internal bool DoesCoreEnterCone(Vector3d cylinderCenter, Fixed64 cylinderHeight,
            Vector3d coneCenter, FixedQuaternion rotation, Fixed64 height, Fixed64 radius)
        {
            WideRationalBasis3d basis = new(rotation);
            // The chord already has scale 2Q times the cone basis denominator.
            StrictFiniteChord core = CreateStrictFiniteChord(coneCenter, rotation, Signed192.Raw(height),
                cylinderCenter, new WideRationalBasis3d(FixedQuaternion.Identity), Vector3d.Up, cylinderHeight);
            var chord = new StrictFiniteChord(
                WideArithmetic.AddSigned320(core.X, Signed320.ExtendValue(Project(basis.Xx, basis.Xz))),
                WideArithmetic.AddSigned320(core.Y, Signed320.ExtendValue(Project(basis.Yx, basis.Yz))),
                WideArithmetic.AddSigned320(core.Z, Signed320.ExtendValue(Project(basis.Zx, basis.Zz))),
                core.Dx, core.Dy, core.Dz, core.Scale, core.HalfHeight);
            Span<Signed576> radial = stackalloc Signed576[3];
            GetStrictRadialPolynomial(chord, radial);
            return DoesStrictChordEnterOffsetConeSide(chord, radial, height, radius, default);
        }
    }
}
