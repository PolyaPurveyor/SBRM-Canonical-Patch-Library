#ifndef CHAI_MESH_INFO_H
#define CHAI_MESH_INFO_H
#include "sbrm/core/SBRM_Core.h"

namespace sbrm
{
  // -----------------------------------------------------------------------------
  // cEdgeKey for undirected edges (fixed operator== signature) + hash
  // -----------------------------------------------------------------------------
  struct cEdgeKey
  {
    unsigned int x1, x2;

    cEdgeKey(unsigned int i, unsigned int j)
    {
      if (i < j) { x1 = i; x2 = j; }
      else       { x1 = j; x2 = i; }
    }

    bool operator==(cEdgeKey const& other) const {
      return x1 == other.x1 && x2 == other.x2;
    }
  };
}

namespace std
{
  template<> struct hash<sbrm::cEdgeKey> 
  {
    size_t operator()(sbrm::cEdgeKey const& e) const noexcept
    {return (size_t(e.x1) << 32) ^ e.x2;}
  };
}

namespace sbrm
 {
  // -----------------------------------------------------------------------------
  // Mesh wrapper holding a single cMultiMesh, adjacency data, and a tool radius
  // -----------------------------------------------------------------------------
  struct cMeshInfo
  {
    chai3d::cMultiMesh* multi_mesh = nullptr;
    std::unordered_map<cEdgeKey, std::pair<unsigned int, unsigned int>> edgeAdj;
    std::vector<std::vector<unsigned int>> vertAdj;
    double toolradius = 0.01;

    // Safe constructor: allocates, loads, builds adjacency
    explicit cMeshInfo(const std::string& mesh_file, double radius = 0.01) : toolradius(radius > 0.0 ? radius : 0.01)
    {
      multi_mesh = new chai3d::cMultiMesh();
      if (!multi_mesh)
        throw std::runtime_error("Failed to allocate chai3d::cMultiMesh");

      if (!multi_mesh->loadFromFile(mesh_file))
        {
          delete multi_mesh;
          multi_mesh = nullptr;
          throw std::runtime_error("Failed to load mesh: " + mesh_file);
        }
      edgeAdj = buildEdgeAdj(multi_mesh);
      vertAdj = buildVertexAdj(multi_mesh);
    }

    explicit cMeshInfo(chai3d::cMultiMesh& base_multi_mesh, double radius = 0.01) : toolradius(radius > 0.0 ? radius : 0.01)
    {
      //Copy the material, texture, mesh/geometric and collision daa from a base multi_mesh
      multi_mesh = base_multi_mesh.copy(true,true,true,true);
      if (!multi_mesh)
        throw std::runtime_error("Failed to allocate chai3d::cMultiMesh");
      edgeAdj = buildEdgeAdj(multi_mesh);
      vertAdj = buildVertexAdj(multi_mesh);
    }

    ~cMeshInfo() {delete multi_mesh;}

    // Build edge → (faceA, faceB) adjacency map
    static std::unordered_map<cEdgeKey, std::pair<unsigned int, unsigned int>> buildEdgeAdj(chai3d::cMultiMesh* multi_mesh)
    {
      std::unordered_map<cEdgeKey, std::pair<unsigned int, unsigned int>> edge_adj;
      chai3d::cMesh* mesh = multi_mesh->getMesh(0);

      auto& triangles   = mesh->m_triangles;
      const unsigned int nTri = mesh->getNumTriangles();

      for (unsigned int k = 0; k < nTri; ++k)
        {
          unsigned int idx[3] =
            { triangles->getVertexIndex0(k),
              triangles->getVertexIndex1(k),
              triangles->getVertexIndex2(k)};

          for (int e = 0; e < 3; ++e)
            {
              cEdgeKey key(idx[e], idx[(e+1)%3]);
              auto it = edge_adj.find(key);
              if (it == edge_adj.end())
                edge_adj[key] = {k, UINT_MAX};

              else
                it->second.second = k;
            }
        }
      return edge_adj;
    }

    // Build vertex → incident faces adjacency
    static std::vector<std::vector<unsigned int>> buildVertexAdj(chai3d::cMultiMesh* multi_mesh)
    {
      chai3d::cMesh* mesh = multi_mesh->getMesh(0);
      std::vector<std::vector<unsigned int>> V(mesh->getNumVertices());

      auto& triangles   = mesh->m_triangles;
      const unsigned int nTri = mesh->getNumTriangles();

      for (unsigned int k = 0; k < nTri; ++k)
        {
          uint i0 = triangles->getVertexIndex0(k),
            i1 = triangles->getVertexIndex1(k),
            i2 = triangles->getVertexIndex2(k);
          V[i0].push_back(k); V[i1].push_back(k); V[i2].push_back(k);
        }
      return V;
    }
  };

} //namespace sbrm

#include <functional>

#endif
