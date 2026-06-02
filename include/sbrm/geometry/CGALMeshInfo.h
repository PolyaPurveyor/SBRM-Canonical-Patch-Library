#ifndef CGAL_MESH_INFO_H
#define CGAL_MESH_INFO_H
#include "sbrm/core/SBRM_Core.h"
#include "sbrm/device/DeviceManager.h"
#include <cstdint>
#include <CGAL/polygon_mesh_processing.h>

namespace sbrm
{
  // ==================== cCGALMeshInfo (LOCAL-frame tree) ====================
  struct cCGALMeshInfo
  {
    // CHAI3D model (owned if constructed from filename; borrowed if from pointer)
    chai3d::cMultiMesh*  multi_mesh      = nullptr; //cMultiMesh object
    bool         ownsMulti  = false; //Does the struct own the multi_mesh
    std::string  filename; //Filename if applicable

    // CGAL (LOCAL-frame)
    CGAL_SurfaceMesh  smesh; //CGAL SurfaceMesh
    CGAL_AABBTree     tree; //CGAL AABBtree for the mesh 
    CGAL_SurfaceMesh::Property_map<CGAL_FaceIndex, unsigned int> face_index; //Face Index map

    // LOCAL vertex index -> incident CHAI triangle indices
    std::vector<std::vector<unsigned int>> vertAdj; //Adjacenct List
    // ==================== Curvature cache (per-vertex) ====================

    // Mean curvature (signed) and Gaussian curvature
    CGAL_SurfaceMesh::Property_map<CGAL_VertexIndex, double> vH; //Mean curvature map 
    CGAL_SurfaceMesh::Property_map<CGAL_VertexIndex, double> vK; //Gaussian curvature map
    CGAL_SurfaceMesh::Property_map<CGAL_VertexIndex, double> vAbsH; //Absolute value of the mean curvature 

    // Normals used for curvature computation (optional but useful)
    CGAL_SurfaceMesh::Property_map<CGAL_VertexIndex, CGAL_Vector3> vN; //Vertex normals

    // Principal curvatures + directions (CGAL-native packed struct)
    using CGAL_PMP_PCD = CGAL::Polygon_mesh_processing::Principal_curvatures_and_directions<CGAL_Kernel>;
    CGAL_SurfaceMesh::Property_map<CGAL_VertexIndex, CGAL_PMP_PCD> vPCD; //Principal directions and curvatures

    // Optional: split-out maps (handy later, not required by ICC)
    CGAL_SurfaceMesh::Property_map<CGAL_VertexIndex, double> vKmin, vKmax;  //Min and max principle curvatures
    CGAL_SurfaceMesh::Property_map<CGAL_VertexIndex, CGAL_Vector3> vDmin, vDmax;  //Min and max principle directions

    // Flags + ready bit
    CGAL_SurfaceMesh::Property_map<CGAL_VertexIndex, std::uint8_t> vCurvFlags; //Flag list
    bool curvatureReady = false;

    static constexpr std::uint8_t CURV_VALID = 1u << 0;
    static constexpr std::uint8_t CURV_HAS_NORMALS = 1u << 1;
    static constexpr std::uint8_t CURV_HAS_PCD = 1u << 2;

    double avg_edge_length;
    double ball_radius = -1;
    double ball_radius_over_L;


    // ---- Build from FILE (owns the CHAI model) ----
    explicit cCGALMeshInfo(const std::string& mesh_file, bool positive_ball_radius = true): multi_mesh(new chai3d::cMultiMesh()), ownsMulti(true), filename(mesh_file)
    {
      if (!multi_mesh->loadFromFile(filename))
        {
          delete multi_mesh; multi_mesh = nullptr;
          throw std::runtime_error("cCGALMeshInfo: failed to load mesh: " + filename);
        }

      for (unsigned m = 0; m < multi_mesh->getNumMeshes(); ++m)
        {
          chai3d::cMesh* submesh = multi_mesh->getMesh(m);
          if (submesh) submesh->computeAllNormals();
        }

      chai3d::cMesh* sub = multi_mesh->getMesh(0);
      if (!sub) throw std::runtime_error("cCGALMeshInfo: missing submesh[0]");

      smesh.clear();
      tree.clear();

      unsigned int nV = sub->getNumVertices(), nT = sub->getNumTriangles();
      std::vector<CGAL_SurfaceMesh::Vertex_index> vmap(nV);

      // Insert vertices (LOCAL)
      for (unsigned int i = 0; i < nV; ++i)
        {
          cVec3 p = sub->m_vertices->getLocalPos(i);
          vmap[i] = smesh.add_vertex(CGAL_Point3(p.x(), p.y(), p.z()));
        }

      // Face property map (CGAL face -> CHAI triangle index)
      bool created = false;
      std::tie(face_index, created) = smesh.add_property_map<CGAL_FaceIndex, unsigned int>("f:chai_index", 0);

      // Prepare vertex adjacency (size nV)
      vertAdj.assign(nV, {});

      // Insert faces and build vertex->face adjacency in ONE pass
      auto& tris = sub->m_triangles;
      for (unsigned int k = 0; k < nT; ++k)
        {
          uint i0 = tris->getVertexIndex0(k),
            i1 = tris->getVertexIndex1(k),
            i2 = tris->getVertexIndex2(k);

          CGAL_FaceIndex f = smesh.add_face(vmap[i0], vmap[i1], vmap[i2]);
          if (f != CGAL_SurfaceMesh::null_face()) face_index[f] = k;

          vertAdj[i0].push_back(k); vertAdj[i1].push_back(k);  vertAdj[i2].push_back(k);
        }

      avg_edge_length = meanUniqueEdgeLength(smesh);
      if (positive_ball_radius)
        ball_radius = 3*avg_edge_length;
      else
        ball_radius = -1;

      if (ball_radius > 0)
        ball_radius_over_L = ball_radius/avg_edge_length;
      else
        ball_radius_over_L = -1;

      // Build AABB (LOCAL-frame)
      tree.rebuild(faces(smesh).first, faces(smesh).second, smesh);
      tree.accelerate_distance_queries();

      //Curvature computation
      CurvatureComp(true,false,false);
    }

    // ---- Build from ALREADY-LOADED model (no file I/O; borrows pointer) ----
    explicit cCGALMeshInfo(chai3d::cMultiMesh* model, bool positive_ball_radius = true) : multi_mesh(model), ownsMulti(false)
    {
      if (!multi_mesh || multi_mesh->getNumMeshes() == 0)
        throw std::runtime_error("cCGALMeshInfo: null or empty cMultiMesh");
      for (unsigned m = 0; m < multi_mesh->getNumMeshes(); ++m)
	      {
          chai3d::cMesh* submesh = multi_mesh->getMesh(m);
          if (submesh) submesh->computeAllNormals();
        }

      chai3d::cMesh* sub = multi_mesh->getMesh(0);
      if (!sub) throw std::runtime_error("cCGALMeshInfo: missing submesh[0]");

      smesh.clear();
      tree.clear();

      unsigned int nV = sub->getNumVertices(), nT = sub->getNumTriangles();
      std::vector<CGAL_SurfaceMesh::Vertex_index> vmap(nV);

      // Insert vertices (LOCAL)
      for (unsigned int i = 0; i < nV; ++i)
        {
          cVec3 p = sub->m_vertices->getLocalPos(i);
          vmap[i] = smesh.add_vertex(CGAL_Point3(p.x(), p.y(), p.z()));
        }

      // Face property map (CGAL face -> CHAI triangle index)
      bool created = false;
      std::tie(face_index, created) = smesh.add_property_map<CGAL_FaceIndex, unsigned int>("f:chai_index", 0);

      // Prepare vertex adjacency (size nV)
      vertAdj.assign(nV, {});

      // Insert faces and build vertex->face adjacency in ONE pass
      auto& tris = sub->m_triangles;
      for (unsigned int k = 0; k < nT; ++k)
        {
          uint i0 = tris->getVertexIndex0(k),
            i1 = tris->getVertexIndex1(k),
            i2 = tris->getVertexIndex2(k);

          CGAL_FaceIndex f = smesh.add_face(vmap[i0], vmap[i1], vmap[i2]);
          if (f != CGAL_SurfaceMesh::null_face()) face_index[f] = k;

          vertAdj[i0].push_back(k); vertAdj[i1].push_back(k); vertAdj[i2].push_back(k);
        }


      avg_edge_length = meanUniqueEdgeLength(smesh);
      if (positive_ball_radius)
        ball_radius = 3*avg_edge_length;
      else
        ball_radius = -1;

      if (ball_radius > 0)
        ball_radius_over_L = ball_radius/avg_edge_length;
      else
        ball_radius_over_L = -1;


      // Build AABB (LOCAL-frame)
      tree.rebuild(faces(smesh).first, faces(smesh).second, smesh);
      tree.accelerate_distance_queries();

      //Curvature computation
      CurvatureComp(true,false,false);
    }

    ~cCGALMeshInfo()
    {
      if (ownsMulti) { delete multi_mesh; multi_mesh = nullptr; }
    }

    void configureHaptics(const DeviceContext& ctx, double mu_s=0.3, double mu_d=0.2, double collisionRadius=-1.0)
    {
      multi_mesh->setHapticEnabled(true,true);
      for (unsigned m = 0; m < multi_mesh->getNumMeshes(); ++m)
	      {
          double K = 0.8*ctx.maxStiffness;
          chai3d::cMesh* submesh = multi_mesh->getMesh(m);

          if (submesh)
            {
              submesh->setHapticEnabled(true);
              submesh->m_material->setStiffness(K);
              submesh->m_material->setStaticFriction(mu_s);
              submesh->m_material->setDynamicFriction(mu_d);
              if (!submesh->getCollisionDetector())
                submesh->createAABBCollisionDetector(collisionRadius>0?collisionRadius:ctx.toolRadius);
            }
        }

    }

    double meanUniqueEdgeLength(const CGAL_SurfaceMesh& smesh)
    {
      double sum = 0.0;
      std::size_t m = 0;

      for (CGAL_EdgeIndex e : edges(smesh))
        {
          CGAL_HalfedgeIndex h = halfedge(e, smesh);
          CGAL_VertexIndex v0 = source(h, smesh);
          CGAL_VertexIndex v1 = target(h, smesh);

          const CGAL_Point3& p0 = smesh.point(v0);
          const CGAL_Point3& p1 = smesh.point(v1);

          sum += std::sqrt(CGAL::squared_distance(p0, p1));
          ++m;
        }

      return (m > 0) ? (sum / (double)m) : 0.0;
    }


    // Compute ICC curvature and cache per-vertex (H, K, |H|) and (optionally) principal curvatures/directions.
    // ballRadius < 0  => incident-faces neighborhood (fast default)
    // ballRadius > 0  => ball neighborhood (smoother, more cost)
    // computeNormals   => if true, compute/store vN and pass as vertex_normal_map
    // computePrincipal => if true, request principal curvatures + directions into vPCD (and optionally split maps)
    void CurvatureComp(bool computeNormals = true, bool computePrincipal = false, bool splitPrincipalMaps = false)
    {
      namespace PMP = CGAL::Polygon_mesh_processing;
      
      // ---- Ensure property maps exist ----
      bool created = false;

      std::tie(vH, created)        = smesh.add_property_map<CGAL_VertexIndex, double>("v:mean_curvature", 0.0);
      std::tie(vK, created)        = smesh.add_property_map<CGAL_VertexIndex, double>("v:gauss_curvature", 0.0);
      std::tie(vAbsH, created)     = smesh.add_property_map<CGAL_VertexIndex, double>("v:abs_mean_curvature", 0.0);
      std::tie(vCurvFlags, created)= smesh.add_property_map<CGAL_VertexIndex, std::uint8_t>("v:curv_flags", 0);

      std::tie(vN, created)        = smesh.add_property_map<CGAL_VertexIndex, CGAL_Vector3>("v:curv_normal", CGAL_Vector3(0,0,1));

      std::tie(vPCD, created)      = smesh.add_property_map<CGAL_VertexIndex, CGAL_PMP_PCD>("v:principal_curvatures_and_directions", CGAL_PMP_PCD());

      // Optional split-out maps (only created if you might use them)
      if (splitPrincipalMaps)
        {
          std::tie(vKmin, created) = smesh.add_property_map<CGAL_VertexIndex, double>("v:k_min", 0.0);
          std::tie(vKmax, created) = smesh.add_property_map<CGAL_VertexIndex, double>("v:k_max", 0.0);
          std::tie(vDmin, created) = smesh.add_property_map<CGAL_VertexIndex, CGAL_Vector3>("v:d_min", CGAL_Vector3(1,0,0));
          std::tie(vDmax, created) = smesh.add_property_map<CGAL_VertexIndex, CGAL_Vector3>("v:d_max", CGAL_Vector3(0,1,0));
        }

      // ---- Normals (recommended for scanned meshes) ----
      if (computeNormals)
        {
          PMP::compute_vertex_normals(smesh, vN);
          for (CGAL_VertexIndex v : vertices(smesh))
            vCurvFlags[v] = (std::uint8_t)(vCurvFlags[v] | CURV_HAS_NORMALS);
        }

      // ---- Build named parameters: request outputs you want ----
      auto params = CGAL::parameters::vertex_mean_curvature_map(vH)
        .vertex_Gaussian_curvature_map(vK);

      if (computeNormals)
        params = params.vertex_normal_map(vN);

      if (ball_radius > 0.0)
        params = params.ball_radius(ball_radius);

      if (computePrincipal)
        params = params.vertex_principal_curvatures_and_directions_map(vPCD);

      // ---- Run ICC ----
      PMP::interpolated_corrected_curvatures(smesh, params);

      // ---- Post-process: |H| + flags (and optionally split principal maps) ----
      for (CGAL_VertexIndex v : vertices(smesh))
        {
          double H = vH[v];
          vAbsH[v] = std::fabs(H);

          std::uint8_t f = vCurvFlags[v];
          f |= CURV_VALID;

          if (computePrincipal)
            {
              f |= CURV_HAS_PCD;

              if (splitPrincipalMaps)
                {
                  const auto PC = vPCD[v];          // CGAL struct
                  vKmin[v] = PC.min_curvature;
                  vKmax[v] = PC.max_curvature;
                  vDmin[v] = PC.min_direction;
                  vDmax[v] = PC.max_direction;
                }
            }

          vCurvFlags[v] = f;
        }

      curvatureReady = true;
    }
  };

}//namespace sbrm


#endif
