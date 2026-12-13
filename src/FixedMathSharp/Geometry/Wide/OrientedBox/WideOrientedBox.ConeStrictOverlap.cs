//=======================================================================
// WideOrientedBox.ConeStrictOverlap.cs
//=======================================================================
// MIT License, Copyright (c) 2024-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;

namespace FixedMathSharp.Geometry;

/// <content>Tests strict overlap of finite cones and oriented boxes.</content>
internal static partial class WideOrientedBox
{
    /// <summary>
    /// Tests positive-volume overlap of a local-+Y cone and an oriented box.
    /// Both rotations are normalized. Height, radius, and half-extents are positive.
    /// </summary>
    internal static bool DoesCenteredConePenetrateBox(
        Vector3d coneCenter, FixedQuaternion coneRotation, Fixed64 height, Fixed64 radius,
        Vector3d boxCenter, FixedQuaternion boxRotation, Vector3d halfExtents)
    {
        // The cone center is interior. If no box face enters the connected
        // open cone, the center determines whether the entire cone is enclosed.
        if (IsPointStrictlyInsideBox(coneCenter, boxCenter, boxRotation, halfExtents))
            return true;

        Span<Vector3d> vertices = stackalloc Vector3d[8];
        GetBoxHullVertices(halfExtents, vertices);
        ScaledRigidFrame3d frame = ScaledRigidFrame3d.Rigid(boxCenter, boxRotation);
        ReadOnlySpan<int> triangles = BoxHullTriangles;
        for (int index = 0; index < triangles.Length; index += 3)
        {
            FixedTriangle face = new(vertices[triangles[index]], vertices[triangles[index + 1]], vertices[triangles[index + 2]]);
            if (WideFiniteAxisIntersection.DoesCenteredFiniteConePenetrateTriangle(
                    coneCenter, coneRotation, height, radius, face, frame))
                return true;
        }
        return false;
    }
}
