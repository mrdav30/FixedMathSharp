//=======================================================================
// TriangleCylinderContact.cs
//=======================================================================
// MIT License, Copyright (c) 2024-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using static FixedMathSharp.Geometry.CylinderContactAlgebra;
using static FixedMathSharp.WideArithmetic;

namespace FixedMathSharp.Geometry;

/// <summary>Complete finite-cylinder/triangle support-fan contact ownership.</summary>
internal static class TriangleCylinderContact
{
    internal static bool TryGetContact(FixedTriangle triangle, Vector3d origin, FixedQuaternion rotation,
        Vector3d cylinderCenter, FixedQuaternion cylinderRotation, Signed192 height, Fixed64 radius,
        out FixedContactAnchors contact, out bool isCapFaceContact,
        Vector2d coreDirection = default, Fixed64 coreLength = default)
    {
        contact = default; isCapFaceContact = false;
        if (triangle.IsDegenerate)
            return false;
        var geometry = new TriangleCircularGeometry(triangle, origin, rotation,
            cylinderCenter, cylinderRotation, height, radius);
        return TryGetContact(triangle, geometry, origin, rotation, cylinderCenter, cylinderRotation,
            height, radius, out contact, out isCapFaceContact, coreDirection, coreLength);
    }

    internal static bool TryGetContact(FixedTriangle triangle, in ScaledRigidFrame3d sourceFrame,
        Vector3d cylinderCenter, FixedQuaternion cylinderRotation, Signed192 height, Fixed64 radius,
        out FixedContactAnchors contact, out bool isCapFaceContact,
        Vector2d coreDirection = default, Fixed64 coreLength = default)
    {
        if (sourceFrame.IsRigid)
            return TryGetContact(triangle, sourceFrame.RigidOrigin, sourceFrame.Rotation,
                cylinderCenter, cylinderRotation, height, radius, out contact, out isCapFaceContact, coreDirection, coreLength);
        contact = default; isCapFaceContact = false;
        var geometry = new TriangleCircularGeometry(triangle, sourceFrame, cylinderCenter, cylinderRotation, height, radius);
        // Authored area can be sub-epsilon while exact scale gives a large
        // physical face. Only exact collapse invalidates the affine fan.
        if (geometry.FaceNormal.IsZero) return false;
        return TryGetContact(triangle, geometry, cylinderCenter, cylinderRotation, cylinderCenter, cylinderRotation,
            height, radius, out contact, out isCapFaceContact, coreDirection, coreLength);
    }

    internal static bool DoesPenetrate(FixedTriangle triangle, in ScaledRigidFrame3d sourceFrame,
        Vector3d center, FixedQuaternion rotation, Signed192 height, Fixed64 radius,
        Vector2d coreDirection = default, Fixed64 coreLength = default)
    {
        var geometry = sourceFrame.IsRigid
            ? new TriangleCircularGeometry(triangle, sourceFrame.RigidOrigin, sourceFrame.Rotation, center, rotation, height, radius)
            : new TriangleCircularGeometry(triangle, sourceFrame, center, rotation, height, radius);
        if (geometry.FaceNormal.IsZero) return false;
        return TryGetContact(triangle, geometry, center, rotation, center, rotation, height, radius,
            out _, out _, coreDirection, coreLength, strictOnly: true);
    }

    // Certify a separating side or end plane, or a vertex or edge strictly
    // inside the slab, before solving the full support fan. WithCore leaves at most
    // 339 coordinate bits. Both squared projections together fit 832 bits.
    private static bool? ClassifySlabVertices(in TriangleCircularGeometry geometry,
        in WideDirection3d end, Vector2d direction)
    {
        long x = direction.X.m_rawValue, z = direction.Y.m_rawValue;
        Signed576 extent = AddSigned576(MultiplySigned576(end.X, x), MultiplySigned576(end.Z, z));
        Signed192 normSquared = AddSigned192(Fixed64.GetExactRawProduct(direction.X, direction.X),
            Fixed64.GetExactRawProduct(direction.Y, direction.Y));
        Signed832 bound = MultiplySigned832(MultiplySigned576ToSigned832(geometry.Radius, geometry.Radius), normSquared);
        int outsideSide = 0, outsideEnd = 0, previousSide = 0;
        for (int i = 0; i < 3; i++)
        {
            WideDirection3d p = geometry.Vertex(i);
            Signed576 side = SubtractSigned576(MultiplySigned576(p.X, z), MultiplySigned576(p.Z, x));
            Signed832 distance = MultiplySigned576ToSigned832(side, side);
            if (SubtractSigned832(distance, bound).Sign >= 0)
                outsideSide += side.Sign;

            Signed576 along = AddSigned576(MultiplySigned576(p.X, x), MultiplySigned576(p.Z, z));
            Signed576 excess = SubtractSigned576(Absolute(along), extent);
            if (excess.Sign > 0)
            {
                Signed832 axial = MultiplySigned576ToSigned832(excess, excess);
                if (SubtractSigned832(axial, bound).Sign >= 0)
                {
                    outsideEnd += along.Sign;
                    continue;
                }
                distance = AddSigned832(distance, axial);
            }
            if (SubtractSigned576(Absolute(p.Y), geometry.HalfHeight).Sign >= 0)
                continue;

            // Both endpoints are strictly between the tip planes and caps.
            // Their entire edge stays there. Opposite sides therefore put
            // the crossing of the core line strictly inside the stadium.
            if (SubtractSigned832(distance, bound).Sign < 0 || previousSide * side.Sign < 0)
                return true;
            previousSide = side.Sign;
        }
        return Math.Abs(outsideSide) == 3 || Math.Abs(outsideEnd) == 3 ? false : null;
    }

    private static bool TryGetContact(FixedTriangle triangle, in TriangleCircularGeometry inputGeometry,
        Vector3d origin, FixedQuaternion rotation, Vector3d cylinderCenter, FixedQuaternion cylinderRotation,
        Signed192 height, Fixed64 radius, out FixedContactAnchors contact, out bool isCapFaceContact,
        Vector2d coreDirection, Fixed64 coreLength, bool strictOnly = false)
    {
        contact = default; isCapFaceContact = false;
        WideDirection3d coreOffset = default, coreAxis = default;
        TriangleCircularGeometry coreGeometry;
        scoped ref readonly TriangleCircularGeometry geometry = ref inputGeometry;
        if (coreLength != Fixed64.Zero)
        {
            coreGeometry = inputGeometry.WithCore(coreDirection, coreLength, out coreOffset);
            geometry = ref coreGeometry;
            if (strictOnly && ClassifySlabVertices(geometry, coreOffset, coreDirection) is bool result)
                return result;
            coreAxis = new WideDirection3d(Signed576.ExtendValue(Signed192.Raw(coreDirection.X)), default,
                Signed576.ExtendValue(Signed192.Raw(coreDirection.Y)));
        }
        Span<ulong> values = stackalloc ulong[ConvexContactCandidate.Slots * Words];
        Span<int> signs = stackalloc int[ConvexContactCandidate.Slots];
        Span<ulong> direction = stackalloc ulong[3 * Words];
        Span<int> directionSigns = stackalloc int[3];
        if (!TriangleCylinderAnalyticFeatures.TryGetBest(geometry, coreOffset, coreAxis, values, signs, direction, directionSigns,
                out int gapSign, out int mask, out int coreSign, out bool faceMinimumCertified))
            return false;
        if (strictOnly && (gapSign == 0 || faceMinimumCertified)) return gapSign > 0;
        bool strictOverlap = gapSign > 0;
        var best = new ConvexContactCandidate(values, signs, gapSign);
        TriangleCircularGeometry endpointGeometry;
        scoped ref readonly TriangleCircularGeometry analyticGeometry = ref geometry;
        if (coreSign != 0)
        {
            endpointGeometry = geometry.AtCoreRegion(coreOffset, coreSign);
            analyticGeometry = ref endpointGeometry;
        }
        analyticGeometry.GetAnalyticDepth(best, directionSigns, mask, out Fixed64 depth, out bool clamped);
        Vector3d normal = default, radialPoint = default, rootPoint = default;
        bool edgeWinner = false;
        int integralRadialMask = 5;
        int cap = directionSigns[1];
        if (radius != Fixed64.Zero && !faceMinimumCertified)
        {
            if (!TriangleCylinderEdgeContacts.TryGetContact(geometry, coreOffset, coreAxis, coreDirection, coreLength,
                    triangle, best, depth, clamped, radius, out edgeWinner, out normal, out radialPoint, out rootPoint, out Fixed64 edgeDepth,
                    out bool edgeClamped, out int edgeMask, out int edgeCap, out int edgeCoreSign, out integralRadialMask, out strictOverlap, materialize: !strictOnly))
                return false;
            if (edgeWinner)
            {
                mask = edgeMask; cap = edgeCap; coreSign = edgeCoreSign;
                depth = edgeDepth; clamped = edgeClamped;
            }
        }
        if (strictOnly) return strictOverlap;
        bool pole = !edgeWinner && directionSigns[0] == 0 && directionSigns[2] == 0;
        if (!edgeWinner)
        {
            normal = WideConvexPrismRelations.GetConvexContactCandidateNormal(best);
            if (!pole && (coreAxis.IsZero || coreSign != 0))
            {
                // Round R*Nrad/|Nrad| directly from the selected exact direction.
                // A sub-raw full-normal component must not erase a finite rim.
                direction.CopyTo(values[..(3 * Words)]);
                directionSigns.CopyTo(signs[..3]);
                Slot(values, 1).Clear(); signs[1] = 0;
                radialPoint = -WideConvexPrismRelations.GetConvexContactCandidateScaledNormal(best, radius);
            }
        }
        Vector3d core = default;
        if (coreSign != 0)
        {
            core = TriangleCapsuleSlabEndpointWitnesses.GetCore(coreDirection, coreLength, coreSign,
                out FixedPointAnchorTerm3d term);
            if (!edgeWinner && radius != Fixed64.Zero)
                radialPoint = TriangleCapsuleSlabEndpointWitnesses.AdjustAnalytic(direction, directionSigns,
                    radius, core, term, radialPoint, out integralRadialMask);
        }
        isCapFaceContact = pole && mask == 7;
        FixedPointAnchor cylinderAnchor = TriangleCircularGeometry.GetSupport(cylinderCenter, cylinderRotation,
            height, radialPoint, cap);
        FixedPointAnchor triangleAnchor;
        if (!coreAxis.IsZero && coreSign == 0)
        {
            TriangleCapsuleSlabWitnesses.GetPoints(geometry, triangle, mask, direction, directionSigns,
                coreOffset, coreDirection, coreLength, ref radialPoint, out Vector3d point,
                out Vector3d coreAndAxialPoint, out FixedPointAnchorTerm3d exactTerm);
            triangleAnchor = new FixedPointAnchor(origin, rotation, point);
            cylinderAnchor = new FixedPointAnchor(cylinderCenter, cylinderRotation, coreAndAxialPoint, radialPoint, exactTerm);
        }
        else if (cap == 0)
        {
            bool admitted = TriangleCylinderWitnesses.TryGetSidePoint(analyticGeometry, triangle, mask,
                direction, directionSigns, out Vector3d point, out Fixed64 axial, out int boundaryCap);
            System.Diagnostics.Debug.Assert(admitted);
            triangleAnchor = new FixedPointAnchor(origin, rotation, point);
            cylinderAnchor = boundaryCap != 0
                ? TriangleCircularGeometry.GetSupport(cylinderCenter, cylinderRotation, height, radialPoint, boundaryCap)
                : new FixedPointAnchor(cylinderCenter, cylinderRotation,
                    new Vector3d(Fixed64.Zero, axial, Fixed64.Zero), radialPoint);
        }
        else
        {
            Vector3d projectedRadial = default;
            Vector3d point = edgeWinner ? rootPoint
                : pole ? TriangleCylinderWitnesses.GetCapPoint(analyticGeometry, triangle, mask, out projectedRadial)
                : TriangleCylinderRimWitnesses.GetAnalyticPoint(analyticGeometry, triangle, mask, direction, directionSigns, cap, analyticGeometry.Radius);
            triangleAnchor = new FixedPointAnchor(origin, rotation, point);
            if (pole)
                cylinderAnchor = new FixedPointAnchor(cylinderCenter, cylinderRotation,
                    cylinderAnchor.LocalPoint, projectedRadial, cylinderAnchor.ExactLocalTerm);
        }
        if (coreSign != 0)
            cylinderAnchor = AddCoreEndpoint(cylinderAnchor, core, coreDirection, coreLength, coreSign, integralRadialMask);
        contact = new FixedContactAnchors(triangleAnchor, cylinderAnchor, normal, depth, clamped);
        return true;
    }

    internal static FixedPointAnchor AddCoreEndpoint(FixedPointAnchor anchor, Vector3d core,
        Vector2d axis, Fixed64 length, int coreSign, int integralRadialMask)
    {
        FixedPointAnchorTerm3d term = TriangleCapsuleSlabEndpointWitnesses.CreateTerm(axis,
            coreSign > 0 ? -length : length, core, integralRadialMask);
        // Stadium slab heights are twice an authored half-thickness, so the
        // cap coordinate is exact and only the half-core residual remains.
        return new FixedPointAnchor(anchor.Origin, anchor.Rotation,
            new Vector3d(core.X, anchor.LocalPoint.Y, core.Z), anchor.LocalDisplacement, term);
    }

}
