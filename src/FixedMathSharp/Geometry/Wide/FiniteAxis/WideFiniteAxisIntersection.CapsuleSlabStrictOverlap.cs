//=======================================================================
// WideFiniteAxisIntersection.CapsuleSlabStrictOverlap.cs
//=======================================================================
// MIT License, Copyright (c) 2024-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

namespace FixedMathSharp.Geometry;

/// <content>
/// Strict overlap with the vertical extrusion of a centered planar capsule.
/// </content>
internal static partial class WideFiniteAxisIntersection
{
    /// <summary>
    /// Tests a finite X/Z capsule slab against a local-+Y capsule, including a
    /// sphere at zero spatial core length. Slab dimensions are positive, spatial
    /// dimensions nonnegative and the rotation an admitted unit quaternion.
    /// </summary>
    internal static bool DoesCapsuleSlabPenetrateCapsule(
        Vector3d slabCenter, Fixed64 slabRotation, Fixed64 slabCoreLength, Fixed64 slabRadius,
        Fixed64 slabHalfThickness, Vector3d capsuleCenter, FixedQuaternion capsuleRotation,
        Fixed64 capsuleCoreLength, Fixed64 capsuleRadius)
    {
        WideRationalBasis3d basis = new(capsuleCoreLength == Fixed64.Zero ? FixedQuaternion.Identity : capsuleRotation);
        Vector2d axis = FixedSegment2d.GetRotatedPositiveYAxis(slabRotation);
        // A vertical core entering the open height interval has no axial
        // gap anywhere in its projection. This includes coplanar spheres.
        if (basis.Yx.IsZero && basis.Yz.IsZero &&
            DoVerticalIntervalsOverlap(slabCenter.Y, slabHalfThickness, capsuleCenter.Y, capsuleCoreLength))
            return DoesSlabFootprintOverlapDisk(slabCenter, axis, slabCoreLength, slabRadius,
                capsuleCenter, capsuleRadius);

        StrictFiniteChord chord = CreateStrictFiniteChord(slabCenter, FixedQuaternion.Identity,
            WideArithmetic.Double(Signed192.Raw(slabHalfThickness)), capsuleCenter, basis,
            Vector3d.Up, capsuleCoreLength);
        Signed320 r = WideArithmetic.MultiplySigned192(Signed192.Raw(slabRadius), chord.Scale);
        Signed320 s = WideArithmetic.MultiplySigned192(Signed192.Raw(capsuleRadius), chord.Scale);
        // World raw coordinates have scale 2*D*Q, D the spatial basis denominator.
        // Keep the planar endpoints at ±D*length*(u,v) in that chart. In particular
        // the native sine/cosine axis need not have exactly unit length.
        Signed192 length = Signed192.NarrowProven(WideArithmetic.MultiplySigned192(
            basis.Denominator, Signed192.Raw(slabCoreLength)));
        return DoesChordEnterCapsuleSlab(chord, axis, length, r, s);
    }

    private static bool DoesChordEnterCapsuleSlab(in StrictFiniteChord chord, Vector2d axis,
        Signed192 length, Signed320 r, Signed320 s)
    {
        Signed192 u = Signed192.Raw(axis.X), v = Signed192.Raw(axis.Y);
        Signed192 k = GetDot(axis, Vector2d.Zero, axis, Vector2d.Zero);
        Signed320 extent = WideArithmetic.MultiplySigned192(length, k);
        Signed320 p = ProjectSlabChord(chord.X, chord.Z, u, v);
        Signed320 dp = ProjectSlabChord(chord.Dx, chord.Dz, u, v);
        if (GetStrictChordBounds(p, dp, WideArithmetic.Negate(extent), extent, default, Signed192.Signed(1),
                out StrictFieldBound lower, out StrictFieldBound upper))
        {
            Signed192 minusU = WideArithmetic.Negate(u);
            Signed320 x = ProjectSlabChord(chord.X, chord.Z, v, minusU);
            Signed320 dx = ProjectSlabChord(chord.Dx, chord.Dz, v, minusU);
            if (DoesSlabSectionPenetrate(chord, x, dx, k, r, s, lower, upper))
                return true;
        }

        // Outside that span the nearest footprint generator is an endpoint.
        // The whole endpoint cylinder belongs to the slab, so test it without
        // clipping the chord again. Equality handles a chord fixed at the seam.
        Signed320 end = WideArithmetic.AddSigned320(p, dp);
        if (dp.Sign < 0)
            (p, end) = (end, p);
        return DoesChordEnterSlabEnd(chord, WideArithmetic.AddSigned320(p, extent), u, v, length, r, s)
            || DoesChordEnterSlabEnd(chord, WideArithmetic.SubtractSigned320(extent, end), u, v,
                WideArithmetic.Negate(length), r, s);
    }

    private static bool DoesChordEnterSlabEnd(in StrictFiniteChord chord, Signed320 gap,
        Signed192 u, Signed192 v, Signed192 offset, Signed320 r, Signed320 s)
    {
        if (gap.Sign > 0)
            return false;
        Signed320 x = WideArithmetic.AddSigned320(chord.X, WideArithmetic.MultiplySigned192(offset, u));
        Signed320 z = WideArithmetic.AddSigned320(chord.Z, WideArithmetic.MultiplySigned192(offset, v));
        return DoesStrictChordPenetrateCylinder(new StrictFiniteChord(
            x, chord.Y, z, chord.Dx, chord.Dy, chord.Dz, chord.Scale, chord.HalfHeight), r, s);
    }

    private static bool DoVerticalIntervalsOverlap(
        Fixed64 slabY, Fixed64 halfThickness, Fixed64 centerY, Fixed64 height)
    {
        Signed192 separation = WideArithmetic.Absolute(WideArithmetic.SubtractSigned192(
            Signed192.Raw(centerY), Signed192.Raw(slabY)));
        Signed192 reach = WideArithmetic.AddSigned192(Signed192.Raw(height),
            WideArithmetic.Double(Signed192.Raw(halfThickness)));
        return WideArithmetic.SubtractSigned192(reach, WideArithmetic.Double(separation)).Sign > 0;
    }

    private static bool DoesSlabFootprintOverlapDisk(Vector3d slabCenter, Vector2d direction,
        Fixed64 length, Fixed64 radius, Vector3d center, Fixed64 solidRadius) =>
        DoCenteredCapsulesOverlap(new Vector2d(slabCenter.X, slabCenter.Z), direction, length, radius,
            new Vector2d(center.X, center.Z), new Vector2d(0, 1), Fixed64.Zero, solidRadius, strict: true);

    private static Signed320 ProjectSlabChord(Signed320 x, Signed320 z, Signed192 u, Signed192 v) =>
        Signed320.NarrowValue(WideArithmetic.AddSigned576(
            WideArithmetic.MultiplySigned320(x, u), WideArithmetic.MultiplySigned320(z, v)));

    private static bool DoesSlabSectionPenetrate(in StrictFiniteChord chord,
        Signed320 x, Signed320 dx, Signed192 k, Signed320 r, Signed320 s,
        StrictFieldBound lower, StrictFieldBound upper)
    {
        // In the perpendicular section (x/√k,y), expansion by a ball gives
        // two open strips and four open corner disks around the rectangle.
        Signed320 h = chord.HalfHeight;
        if (DoesSlabStripPenetrate(chord, x, dx, k, WideArithmetic.AddSigned320(r, s), h, lower, upper))
            return true;
        if (s.IsZero)
            return false;
        return DoesSlabStripPenetrate(chord, x, dx, k, r, WideArithmetic.AddSigned320(h, s), lower, upper)
            || DoesSlabRimPenetrate(chord, x, dx, k, r, s, h, lower, upper)
            || DoesSlabRimPenetrate(chord, x, dx, k, r, s, WideArithmetic.SubtractSigned320(default, h), lower, upper);
    }

    private static bool DoesSlabStripPenetrate(in StrictFiniteChord chord,
        Signed320 x, Signed320 dx, Signed192 k, Signed320 width, Signed320 height,
        StrictFieldBound lower, StrictFieldBound upper)
    {
        if (!ClipStrictChordBounds(chord.Y, chord.Dy, WideArithmetic.SubtractSigned320(default, height),
                height, default, Signed192.Signed(1), ref lower, ref upper))
            return false;
        Signed576 bound = WideArithmetic.MultiplySigned576(WideArithmetic.MultiplySigned320(width, width), k);
        return HasNegativeStrictFieldQuadratic(
            Signed832.ExtendValue(WideArithmetic.SubtractSigned576(WideArithmetic.MultiplySigned320(x, x), bound)),
            Signed832.ExtendValue(WideArithmetic.MultiplySigned576(WideArithmetic.MultiplySigned320(x, dx), 2)),
            Signed832.ExtendValue(WideArithmetic.MultiplySigned320(dx, dx)),
            default, default, Signed192.Signed(1), lower, upper);
    }

    private static bool DoesSlabRimPenetrate(in StrictFiniteChord chord,
        Signed320 x, Signed320 dx, Signed192 k, Signed320 r, Signed320 s, Signed320 cap,
        StrictFieldBound lower, StrictFieldBound upper)
    {
        // (x ± r√k)^2 + k*(y-cap)^2 < k*s². The chord coordinates use
        // <168 bits (D<2^66), projections <202 and k<2^66. Quadratic
        // coefficients use <410 bits, below the strict field sign budget.
        Signed320 y = WideArithmetic.SubtractSigned320(chord.Y, cap);
        Signed576 offset = WideArithmetic.SubtractSigned576(
            WideArithmetic.MultiplySigned320(r, r), WideArithmetic.MultiplySigned320(s, s));
        Signed832 a0 = Signed832.ExtendValue(WideArithmetic.AddSigned576(WideArithmetic.MultiplySigned320(x, x),
            WideArithmetic.MultiplySigned576(WideArithmetic.AddSigned576(
                WideArithmetic.MultiplySigned320(y, y), offset), k)));
        Signed832 a1 = Signed832.ExtendValue(WideArithmetic.MultiplySigned576(WideArithmetic.AddSigned576(
            WideArithmetic.MultiplySigned320(x, dx),
            WideArithmetic.MultiplySigned576(WideArithmetic.MultiplySigned320(y, chord.Dy), k)), 2));
        Signed832 a2 = Signed832.ExtendValue(WideArithmetic.AddSigned576(WideArithmetic.MultiplySigned320(dx, dx),
            WideArithmetic.MultiplySigned576(WideArithmetic.MultiplySigned320(chord.Dy, chord.Dy), k)));
        Signed832 b0 = Signed832.ExtendValue(WideArithmetic.MultiplySigned576(WideArithmetic.MultiplySigned320(x, r), 2));
        Signed832 b1 = Signed832.ExtendValue(WideArithmetic.MultiplySigned576(WideArithmetic.MultiplySigned320(dx, r), 2));
        return HasNegativeStrictFieldQuadratic(a0, a1, a2, b0, b1, k, lower, upper)
            || HasNegativeStrictFieldQuadratic(a0, a1, a2, NegateStrict(b0), NegateStrict(b1), k, lower, upper);
    }
}
