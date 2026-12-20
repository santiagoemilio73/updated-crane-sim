using System;
using System.Collections.Generic;
using UnityEngine;

namespace Sim.Controllers.Payload {
    /// <summary>
    /// A binary STL (a team CAD export, metres) as a Unity mesh. <paramref name="toLocal"/> maps each CAD vertex
    /// into the mesh's local frame. Unity is left-handed, so a map with a negative determinant (any right-handed
    /// to left-handed change of axes) keeps the STL's winding; one with a positive determinant flips it.
    /// </summary>
    public static class StlMesh {
        public static Mesh Parse(byte[] stl, Func<Vector3, Vector3> toLocal, bool handednessFlip, string name) {
            if (stl == null || stl.Length < 84) throw new ArgumentException("not a binary STL: too short");
            int count = BitConverter.ToInt32(stl, 80);
            if (count <= 0 || 84 + 50L * count != stl.Length)
                throw new ArgumentException($"not a binary STL: {count} triangles in {stl.Length} bytes");
            var vertices = new List<Vector3>(count * 3);
            var triangles = new int[count * 3];
            for (int t = 0; t < count; t++) {
                int at = 84 + 50 * t + 12;  // skip the facet normal: recomputed from the vertices
                var v = new Vector3[3];
                for (int k = 0; k < 3; k++, at += 12)
                    v[k] = toLocal(new Vector3(BitConverter.ToSingle(stl, at), BitConverter.ToSingle(stl, at + 4),
                        BitConverter.ToSingle(stl, at + 8)));
                int b = vertices.Count;
                vertices.AddRange(v);
                triangles[3 * t] = b;
                triangles[3 * t + 1] = handednessFlip ? b + 1 : b + 2;
                triangles[3 * t + 2] = handednessFlip ? b + 2 : b + 1;
            }
            var mesh = new Mesh { name = name };
            if (vertices.Count > 65535) mesh.indexFormat = UnityEngine.Rendering.IndexFormat.UInt32;
            mesh.SetVertices(vertices);
            mesh.SetTriangles(triangles, 0);
            mesh.RecalculateNormals();
            mesh.RecalculateBounds();
            return mesh;
        }
    }
}
