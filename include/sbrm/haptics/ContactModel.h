#ifndef CONT_MODEL_H
#define CONT_MODEL_H
#include "sbrm/core/SBRM_Core.h" //chai3d, cContactInfo/cContactResult and important math utilities (cVec3,cMat3) 
#include "sbrm/device/DeviceManager.h" //DeviceContext and interacting with the device as a whole 
#include "sbrm/geometry/GeometryProjections.h" // Geometric utilities for meshes/primitives and their projections
#include "sbrm/geometry/TangentSurface.h" //Canonical Patch logic
#include "sbrm/geometry/ProjectedPath.h" //Path of past projected points  on mesh/primitive
//------------------------------------------------------------------------------
// Contact data
//------------------------------------------------------------------------------
namespace sbrm
{
  struct cContactState
  {
    // ---- Tool state (world frame) ----
    cVec3 toolPosWorld = cVec3(0,0,0);    // tool tip position
    cMat3 toolRotWorld = cMat3(1,0,0,
                               0,1,0,
                               0,0,1);    // tool orientation
    cVec3 toolVelWorld = cVec3(0,0,0);    // linear velocity
    cVec3 toolAngVelWorld = cVec3(0,0,0); // optional, can stay zero if unused
    bool patchActive = false;
    // ---- Projection result ----
    cContactInfo proj_info, contact_info;              // projected point + normal
    double distance = 0.0;             // |toolPos - projectedPoint|
    double penetration = 0.0;          // negative if outside, positive if "inside" / overlapped
    bool inContact = false;            // true if within interaction radius / touching
    cCGALMeshInfo* cgInfo = nullptr;
    ProjectedPathState proj_path;      //Path of projcted points
    TangentPlane can_patch;
    // ---- Mesh identifiers ----
    int meshId      = -1;              // which mesh (if you have multiple)
    int submeshId   = 0;               // which submesh in cMultiMesh
    int triIndex    = -1;              // triangle index in CHAI/CGAL
    int vertIndex0  = -1;
    int vertIndex1  = -1;
    int vertIndex2  = -1;

    // Barycentric coordinates on hit triangle (LOCAL frame of the mesh)
    double baryU = 0.0;
    double baryV = 0.0;
    double baryW = 0.0;

    // ---- Curvature / geometry info at contact ----
    double k1 = 0.0;                   // principal curvature 1
    double k2 = 0.0;                   // principal curvature 2
    cVec3 dir1World = cVec3(0,0,0);       // principal direction 1 (world)
    cVec3 dir2World = cVec3(0,0,0);       // principal direction 2 (world);

    // ---- History / smoothing ----
    cContactInfo prevProj;             // last-frame projection + normal
    cContactInfo prevContact;          // last-frame point + normal
    bool hasPrevContact = false;

    // filtered versions (if you choose to use them)
    cVec3 filteredPoint = cVec3(0,0,0);   // smoothed projected point
    cVec3 filteredNormal = cVec3(0,0,0);  // smoothed normal
    bool hasFiltered = false;

    // frames / time since (or in) contact
    int framesSinceContact = 0;
    int framesInContact    = 0;

    // ---- Convenience helpers ----
    inline void reset()
    {
      //------------------------Tool Data--------------------------------------------------
      toolPosWorld = cVec3(0,0,0);    // tool tip position
      toolRotWorld = cMat3(1,0,0,
                           0,1,0,
                           0,0,1);    // tool orientation
      toolVelWorld = cVec3(0,0,0);    // linear velocity
      toolAngVelWorld = cVec3(0,0,0); // optional, can stay zero if unused
      patchActive = false;
      //-----------------------Projection Data---------------------------------------------
      contact_info.projectedPoint = cVec3(0,0,0); //Zeroing out projection and normal data
      contact_info.surfaceNormal = cVec3(0,0,0);
      proj_info.projectedPoint = cVec3(0,0,0); //Zeroing out projection and normal data
      proj_info.surfaceNormal = cVec3(0,0,0);
      inContact         = false;
      distance          = 0.0;
      penetration       = 0.0;
      delete cgInfo;
      cgInfo = nullptr;
      proj_path.clearProjectedPath();
      can_patch.reset();

      meshId            = -1;
      submeshId         = 0;
      triIndex          = -1;
      vertIndex0        = vertIndex1 = vertIndex2 = -1;
      baryU = baryV = baryW = 0.0;
      k1 = k2 = 0.0;

      prevProj.projectedPoint = cVec3(0,0,0); //Zeroing out projection and normal data
      prevProj.surfaceNormal = cVec3(0,0,0);
      prevContact.projectedPoint = cVec3(0,0,0); //Zeroing out projection and normal data
      prevContact.surfaceNormal = cVec3(0,0,0);
      hasPrevContact    = false;
      hasFiltered       = false;
      framesSinceContact = 0;
      framesInContact    = 0;
    }
    
    inline void init(DeviceContext& ctx,chai3d::cMultiMesh* model)
    {
      //------------------------Tool Data--------------------------------------------------
      toolPosWorld    = ctx.tool_position;
      toolRotWorld    = ctx.tool_orientation;
      toolVelWorld    = ctx.tool_velocity;
      toolAngVelWorld = cVec3(0,0,0); // optional, can stay zero if unused
      patchActive = false;
      //-----------------------Projection Data---------------------------------------------
      contact_info.projectedPoint = cVec3(0,0,0); //Zeroing out projection and normal data
      contact_info.surfaceNormal = cVec3(0,0,0);
      proj_info.projectedPoint = cVec3(0,0,0); //Zeroing out projection and normal data
      proj_info.surfaceNormal = cVec3(0,0,0);
      inContact         = false;
      distance          = 0.0;
      penetration       = 0.0;
      initialize_mesh(model);
      cgInfo->configureHaptics(ctx,0,0,ctx.toolRadius);
      proj_path.initProjectedPath();
      can_patch.reset();
      can_patch.eeRadius = ctx.toolRadius;

      meshId            = 0;
      submeshId         = 0;
    }


    inline bool initialize_mesh(chai3d::cMultiMesh* model)
    {
      if (!model)
        return false;

      delete cgInfo;
      cgInfo = new cCGALMeshInfo(model);
      return true;
    }

    inline bool hasValidTriangle() const {return triIndex >= 0;}

    inline bool isActive() const {return inContact && hasValidTriangle();}

    inline bool buildContactState(DeviceContext& ctx)
    {
      // Update tool kinematics.
      toolPosWorld    = ctx.tool_position;
      toolRotWorld    = ctx.tool_orientation;
      toolVelWorld    = ctx.tool_velocity;
      toolAngVelWorld.set(0,0,0);
      patchActive = can_patch.valid;
      double tool_radius = ctx.toolRadius;
      can_patch.eeRadius = tool_radius;
      cVec3 p,n,q;
      double gap;

      // Default to no-contact.
      inContact   = false;
      distance    = 0.0;
      penetration = 0.0;

      // If the cCGALMeshInfo object, the multimesh inside the object or the main mesh
      // inside the multi-mesh is null, exit the subroutine and return an error.
      if (!cgInfo || !cgInfo->multi_mesh || !cgInfo->multi_mesh->getMesh(0))
        {
          ++framesSinceContact;
          framesInContact = 0;
          contact_info.projectedPoint = cVec3(0,0,0); // Zeroing out the contact point and related normal data
          contact_info.surfaceNormal  = cVec3(0,0,0);
          contact_info.projectedPoint = cVec3(0,0,0); //Zeroing out projection and normal data
          contact_info.surfaceNormal = cVec3(0,0,0);
          hasPrevContact = false;
          return false;
        }
      
      cContactResult proj;

      prevProj = proj_info;
      proj = mesh_proj_blended(*cgInfo,toolPosWorld,prevProj);
      proj_info = proj.info;
      bool patch_ok = can_patch.updateFromContact(toolPosWorld, proj_info);

    if (proj_info.surfaceNormal.lengthsq() > (sbrm::constants::eps_normal * sbrm::constants::eps_normal))
      proj_info.surfaceNormal.normalize();
      else
        {
          ++framesSinceContact;
          framesInContact = 0;
          contact_info.projectedPoint = cVec3(0,0,0); //Zeroing out projection and normal data
          contact_info.surfaceNormal = cVec3(0,0,0);
          hasPrevContact = false;
          return false;
        }

    //Checking normal orientation
    cVec3 dq = toolPosWorld - proj_info.projectedPoint;
    // Keep normal sign continuous across ticks (prevents flicker across triangles)
    if (hasPrevContact)
      {
        if (prevProj.surfaceNormal.lengthsq() > 1e-18)
          {
            if (cDot(proj_info.surfaceNormal,prevProj.surfaceNormal) < 0.0)
              proj_info.surfaceNormal.negate();
          }
      }
    
    gap = cDot(dq, proj_info.surfaceNormal);
    distance  = dq.length();

      if (patchActive)
        {
          if (!patch_ok)
            can_patch.reset();
        }

      // Penetration wrt the virtual plane surface
      penetration = tool_radius - gap;
      inContact   = (penetration > sbrm::constants::eps_distance);

      if (inContact)
        {
          if(hasPrevContact)
            prevContact = contact_info;
          contact_info.projectedPoint = toolPosWorld;
          contact_info.surfaceNormal =  proj_info.surfaceNormal;
          ++framesInContact;
          framesSinceContact = 0;
          hasPrevContact = true;
        }

      else
        {
          ++framesSinceContact;
          framesInContact = 0;
          contact_info.projectedPoint = cVec3(0,0,0); //Zeroing out projection and normal data
          contact_info.surfaceNormal =  proj_info.surfaceNormal;
          hasPrevContact = false;
        }
      
      return inContact;
    }

  };


} //END


/*
      inline bool buildContactState(DeviceContext& ctx,
                                  chai3d::cGenericObject* obj)
    {

      if (!obj)
        {
          ++framesSinceContact;
          framesInContact = 0;
          contact_info.projectedPoint = cVec3(0,0,0); //Zeroing out projection and normal data
          contact_info.surfaceNormal = cVec3(0,0,0);
          hasPrevContact = false;
          return false;
        }

      // Preserve last-frame contact for any downstream smoothing / hysteresis.
      bool isPrimitive =  dynamic_cast<chai3d::cShapeSphere*>(obj) ||dynamic_cast<chai3d::cShapeBox*>(obj)
        || dynamic_cast<chai3d::cShapeCylinder*>(obj) || dynamic_cast<chai3d::cShapeEllipsoid*>(obj) || dynamic_cast<chai3d::cShapeTorus*>(obj);
      if (isPrimitive)
        {
          // Update tool kinematics.
          //ctx.updateFromDevice();
          toolPosWorld    = ctx.tool_position;
          toolRotWorld    = ctx.tool_orientation;
          toolVelWorld    = ctx.tool_velocity;
          toolAngVelWorld.set(0,0,0);
          patchActive = ctx.buttonEngaged;
          double tool_radius = ctx.toolRadius;

          // Default to no-contact.
          inContact   = false;
          distance    = 0.0;
          penetration = 0.0;

          cContactResult proj;

          //Analytic projection for primitives.
          prevProj = proj_info;
          proj = dispatch_projection(obj, toolPosWorld);
          proj_info = proj.info;

          cVec3 q = proj_info.projectedPoint;
          cVec3 n = proj_info.surfaceNormal;
          if (n.lengthsq() > (sbrm::constants::eps_normal * sbrm::constants::eps_normal))
            n.normalize();
          else
            {
              n.set(0,0,1);
              ++framesSinceContact;
              framesInContact = 0;
              contact_info.projectedPoint = cVec3(0,0,0); //Zeroing out projection and normal data
              contact_info.surfaceNormal = cVec3(0,0,0);
              hasPrevContact = false;
              return false;
            }
      
          //Checking normal orientation
          cVec3 dq = toolPosWorld - q;
          distance  = dq.length();
          double gap = cDot(dq,n);
          if(gap < 0.0)
            {
              n.negate();
              gap = -gap;
            }
          proj_info.surfaceNormal = n;

          if(!patchActive)
            {
              ++framesSinceContact;
              framesInContact = 0;
              contact_info.projectedPoint = cVec3(0,0,0); //Zeroing out projection and normal data
              contact_info.surfaceNormal = n;
              hasPrevContact = false;
              return false;
            }

          penetration = tool_radius - gap;
          inContact   = (penetration > sbrm::constants::eps_distance);

          if (inContact)
            {
              if(hasPrevContact)
                prevContact = contact_info;
              contact_info.projectedPoint = toolPosWorld-gap*n;
              contact_info.surfaceNormal = n;
              ++framesInContact;
              framesSinceContact = 0;
              hasPrevContact = true;
            }

          else
            {
              ++framesSinceContact;
              framesInContact = 0;
              contact_info.projectedPoint = cVec3(0,0,0); //Zeroing out projection and normal data
              contact_info.surfaceNormal = n;
              hasPrevContact = false;
            }
      
          return inContact;
        } //primitive

      else
        return false;
    }

 */

#endif
