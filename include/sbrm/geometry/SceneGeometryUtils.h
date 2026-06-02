#ifndef SCENE_GEOM_H
#define SCENE_GEOM_H

#include "sbrm/core/SBRM_Core.h"
#include <optional>
#include <sstream>
#include <string>
#include <iomanip>
#include <fstream>
#include <cstring>
#include <unordered_map>

namespace sbrm
{
	//Global bound computations for geometric primitives and meshes
	bool computeGlobalBounds(chai3d::cMultiMesh* mm, chai3d::cVector3d& bmin, chai3d::cVector3d& bmax);
	// WORLD-space AABB for a single NON-MESH object (no children).
	bool computeGlobalBoundsNonMesh(chai3d::cGenericObject* obj, chai3d::cVector3d& outMin, chai3d::cVector3d& outMax);
	// Returns the new object pointer (replaces 'obj' in its parent). On failure returns nullptr.
	// p0,p1,p2 are interpreted per kind as documented below.
	chai3d::cGenericObject* morphToPrimitive(chai3d::cGenericObject* obj,PrimitiveKind kind,double p0,
		                                 double p1 = 0.0, double p2 = 0.0);
	// Build once after loading your model (per submesh).
	// Draws only edges (no fill) and offsets the copy slightly along vertex normals
	// to prevent z-fighting with the shaded original.
	chai3d::cMesh* makeWireOverlay(chai3d::cWorld* world, chai3d::cMesh* shadedSubmesh, double offsetEps = 5e-4);

	// 3) Attach a light (directional + optional headlight on camera)
	chai3d::cDirectionalLight* addKeyLight(chai3d::cWorld* world, chai3d::cCamera* camera);

	inline std::optional<PrimitiveKind> DetectPrimitive(const chai3d::cGenericObject* obj)
	{
	  if (!obj) return std::nullopt;

	  if (dynamic_cast<const chai3d::cShapeSphere*>(obj))    return PRIM_SPHERE;
	  if (dynamic_cast<const chai3d::cShapeBox*>(obj))       return PRIM_BOX;
	  if (dynamic_cast<const chai3d::cShapeCylinder*>(obj))  return PRIM_CYLINDER; // includes cone special-case
	  if (dynamic_cast<const chai3d::cShapeTorus*>(obj))     return PRIM_TORUS;
	  if (dynamic_cast<const chai3d::cShapeEllipsoid*>(obj)) return PRIM_ELLIPSOID;

	  // Not a supported primitive (e.g., cMesh, cMultiMesh, cShapeLine, etc.)
	  return std::nullopt;
	}




	inline std::string PrimitiveString(const chai3d::cGenericObject* obj)
	{
	  if (!obj) return "null";

	  if (auto kind = DetectPrimitive(obj))
	  {
	    switch (*kind)
	    {
	      case PRIM_SPHERE:    return "Sphere";
	      case PRIM_BOX:       return "Box";
	      case PRIM_CYLINDER:  return "Cylinder";   // Cone handled as cylinder
	      case PRIM_TORUS:     return "Torus";
	      case PRIM_ELLIPSOID: return "Ellipsoid";
	      // PRIM_CONE intentionally omitted
	    }
	  }

	  // Fallback for non-primitive types (Mesh, MultiMesh, Line, etc.)
	  //return obj->getClassName();
	  return std::string("null");
	}

	// 1) Recompute normals for all submeshes
	inline bool ensureNormals(chai3d::cMultiMesh* model)
	{
	  if (!model)
	    return false;
	  for (uint m = 0; m < model->getNumMeshes(); ++m)
	    {
	      chai3d::cMesh* sub = model->getMesh(m);
	      if (!sub)
		continue;
	      sub->computeAllNormals();           // face + vertex normals
	      sub->markForUpdate(false);          // upload to GPU (no normal recompute on GPU)
	    }
	  return true;
	}

  // -- Convert world -> local position for an object's parent chain
  inline void setObjectGlobalPos(chai3d::cGenericObject* obj, const cVec3& Pw)
  {
    using namespace chai3d;
    if (!obj)
      return;
    chai3d::cGenericObject* parent = obj->getParent();
    if (!parent) { obj->setLocalPos(Pw); return; }
    const cMat3 Rp = parent->getGlobalRot();
    const cVec3 Pp = parent->getGlobalPos();
    cVec3 Pl = cTranspose(Rp)*(Pw - Pp);  // Rp^T (Pw-Pp)
    obj->setLocalPos(Pl);
  }

  struct ObjectMeta
  {
    std::string objectMode;     // "primitive" | "mesh" | "unknown" | "none"
    std::string primitiveType;  // "Sphere","Box","Cylinder","Torus","Ellipsoid","unknown","none"
    std::string meshFilename;   // only meaningful if objectMode=="mesh"
    static inline std::unordered_map<const chai3d::cGenericObject*, std::string> s_meshTag;


    // World-space axis-aligned bounding box + dimensions
    chai3d::cVector3d bmin = chai3d::cVector3d(0,0,0);
    chai3d::cVector3d bmax = chai3d::cVector3d(0,0,0);
    chai3d::cVector3d dims = chai3d::cVector3d(0,0,0); // bmax-bmin

    // Pose (world)
    chai3d::cVector3d pos = chai3d::cVector3d(0,0,0);
    chai3d::cQuaternion q;
    chai3d::cMatrix3d R;

    // ---------------- optional tagging ----------------
    // If you want meshFilename to be "automatic", tag it at load time.
    static inline void tagMeshFilename(chai3d::cGenericObject* obj, const std::string& filename)
    {
      if (!obj) return;
      // CHAI has setName/getName in most builds.
      s_meshTag[obj] = filename;
    }

    static inline std::string readTaggedMeshFilename(const chai3d::cGenericObject* obj)
    {
      if (!obj) return std::string();

      auto it = s_meshTag.find(obj);
      if (it == s_meshTag.end())
        return std::string();

      const std::string& nm = it->second;

      auto endsWith = [](const std::string& s, const char* ext)
      {
        const size_t n = std::strlen(ext);
        return s.size() >= n && s.compare(s.size() - n, n, ext) == 0;
      };

      if (endsWith(nm, ".stl") || endsWith(nm, ".obj") || endsWith(nm, ".ply") || endsWith(nm, ".dae"))
        return nm;

      return std::string();
    }

    static inline void untag(chai3d::cGenericObject* obj)
    {
      if (!obj) return;
      s_meshTag.erase(obj);
    }
    // ---------------- core populate ----------------

    inline void setPoseFromObject(const chai3d::cGenericObject* obj)
    {
      if (!obj) return;
      pos = obj->getGlobalPos();
      R   = obj->getGlobalRot();
      q.fromRotMat(R);
    }

    // Compute bounds and dims using your SceneGeometryUtils helpers.
    // - For cMultiMesh: computeGlobalBounds
    // - For primitives/non-mesh objects: computeGlobalBoundsNonMesh
    // Returns true if bounds were computed successfully.
    inline bool computeBoundsFromObject(chai3d::cGenericObject* obj)
    {
      if (!obj) return false;

      chai3d::cVector3d mn, mx;

      // MultiMesh (preferred mesh container)
      if (auto* mm = dynamic_cast<chai3d::cMultiMesh*>(obj))
        {
          if (!computeGlobalBounds(mm, mn, mx))
            return false;

          bmin = mn;
          bmax = mx;
          dims = bmax - bmin;
          return true;
        }

      // Non-mesh object (primitives, lines, etc.)
      if (computeGlobalBoundsNonMesh(obj, mn, mx))
        {
          bmin = mn;
          bmax = mx;
          dims = bmax - bmin;
          return true;
        }

      // Single cMesh isn't handled by computeGlobalBoundsNonMesh by design.
      // If you ever pass a standalone cMesh (not wrapped in cMultiMesh),
      // you have two choices:
      //  (1) wrap it in a cMultiMesh in your app (recommended), OR
      //  (2) add a computeGlobalBounds(cMesh*) utility alongside the others.
      return false;
    }

    // Auto-populate:
    // - objectMode, primitiveType
    // - meshFilename (if mesh + hint or tagged name)
    // - pose
    // - bounds/dims
    //
    // meshFileHint: pass the file path used for loadFromFile(...) if you have it.
    inline bool autoPopulate(chai3d::cGenericObject* obj,
                             const std::string& meshFileHint = std::string())
    {
      objectMode.clear();
      primitiveType.clear();
      meshFilename.clear();
      bmin.zero(); bmax.zero(); dims.zero();
      pos.zero(); R.identity(); q = chai3d::cQuaternion();

      if (!obj)
        {
          objectMode = "none";
          primitiveType = "none";
          return false;
        }

      setPoseFromObject(obj);

      // Classify primitive vs mesh using existing helper
      if (auto kind = DetectPrimitive(obj))
        {
          objectMode = "primitive";
          primitiveType = PrimitiveString(obj); // "Sphere","Box",...
        }
      else if (dynamic_cast<chai3d::cMultiMesh*>(obj) || dynamic_cast<chai3d::cMesh*>(obj))
        {
          objectMode = "mesh";
          primitiveType = "none";

          if (!meshFileHint.empty())
            meshFilename = meshFileHint;
          else
            meshFilename = readTaggedMeshFilename(obj);
        }
      else
        {
          objectMode = "unknown";
          primitiveType = "unknown";
        }

      // Bounds/dims via SceneGeometryUtils (returns false for standalone cMesh)
      const bool haveBounds = computeBoundsFromObject(obj);
      return haveBounds;
    }

    // ---------------- CSV output ----------------
    static inline std::string csvHeader()
    {
      return
        "objectMode,primitiveType,meshFilename,"
        "bminx,bminy,bminz,bmaxx,bmaxy,bmaxz,dimx,dimy,dimz,"
        "posx,posy,posz,qx,qy,qz,qw,"
        "r00,r01,r02,r10,r11,r12,r20,r21,r22";
    }

    inline std::string csvRow() const
    {
      std::ostringstream ss;
      ss << std::setprecision(17);

      ss << objectMode << ","
         << primitiveType << ","
         << "\"" << meshFilename << "\"" << ",";

      ss << bmin.x() << "," << bmin.y() << "," << bmin.z() << ","
         << bmax.x() << "," << bmax.y() << "," << bmax.z() << ","
         << dims.x() << "," << dims.y() << "," << dims.z() << ",";

      ss << pos.x() << "," << pos.y() << "," << pos.z() << ",";

      ss << q.x << "," << q.y << "," << q.z << "," << q.w << ",";

      ss << R(0,0) << "," << R(0,1) << "," << R(0,2) << ","
         << R(1,0) << "," << R(1,1) << "," << R(1,2) << ","
         << R(2,0) << "," << R(2,1) << "," << R(2,2);

      return ss.str();
    }

    inline bool writeCSV(const std::string& path) const
    {
      std::ofstream f(path, std::ios::out | std::ios::trunc);
      if (!f.is_open()) return false;
      f << csvHeader() << "\n" << csvRow() << "\n";
      return true;
    }
  };
} //namespace sbrm
#endif
