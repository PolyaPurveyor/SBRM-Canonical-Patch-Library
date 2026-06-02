#ifndef CONT_UTILS_H
#define CONT_UTILS_H
#include "sbrm/core/SBRM_Core.h"
#include "sbrm/geometry/SceneGeometryUtils.h"
#include "sbrm/geometry/ChaiMeshInfo.h"
#include "sbrm/geometry/CGALMeshInfo.h"

namespace sbrm
{


  //------------------------------------------------------------------------------
  // Sphere
  //------------------------------------------------------------------------------
  cContactResult sphere_proj(chai3d::cShapeSphere* sphere, const cVec3& toolPos);

  //------------------------------------------------------------------------------
  // Ellipsoid
  //------------------------------------------------------------------------------
  cContactResult ellipsoid_proj(chai3d::cShapeEllipsoid* E, const cVec3& toolPos);
  //------------------------------------------------------------------------------
  // Torus
  //------------------------------------------------------------------------------
  cContactResult torus_proj(chai3d::cShapeTorus* T, const cVec3& toolPos);
  //------------------------------------------------------------------------------
  // Box
  //------------------------------------------------------------------------------
  cVec3 getBoxFaceNormalAt(const chai3d::cShapeBox* box, const cVec3& worldPoint);

  cContactResult box_proj(chai3d::cShapeBox* box, const cVec3& toolPos);
  cContactResult box_proj_blended(chai3d::cShapeBox* box, const cVec3& toolPos);

  //------------------------------------------------------------------------------
  // Cylinder
  //------------------------------------------------------------------------------
  cContactResult cylinder_proj(chai3d::cShapeCylinder* cyl, const cVec3& toolPos);
  cContactResult cylinder_proj_blended(chai3d::cShapeCylinder* cyl, const cVec3& toolPos);

  inline cContactResult dispatch_projection(chai3d::cGenericObject* obj, const cVec3& toolPos)
  {
    if (auto s = dynamic_cast<chai3d::cShapeSphere*>(obj))      return sphere_proj(s, toolPos);
    if (auto b = dynamic_cast<chai3d::cShapeBox*>(obj))         return box_proj_blended(b, toolPos);
    if (auto c = dynamic_cast<chai3d::cShapeCylinder*>(obj))    return cylinder_proj_blended(c, toolPos);
    if (auto e = dynamic_cast<chai3d::cShapeEllipsoid*>(obj))   return ellipsoid_proj(e, toolPos);
    if (auto t = dynamic_cast<chai3d::cShapeTorus*>(obj))       return torus_proj(t, toolPos);

    cContactResult out;
    out.info.projectedPoint = obj->getGlobalPos();
    out.info.surfaceNormal  = cVec3(0,0,1);
    return out;
  }


  // -----------------------------------------------------------------------------
  // Projection via CHAI3D collision detector (returns old info if no hit)
  // -----------------------------------------------------------------------------
  cContactResult mesh_proj( const cMeshInfo& meshInfo, const cVec3& Q_world,chai3d::cCollisionRecorder& recorder,const cContactInfo& prevInfo);

  cContactResult mesh_proj_blended( const cCGALMeshInfo& cgInfo,const cVec3& Q_world,const cContactInfo&  prevInfo);
} //namespace sbrm

#endif
