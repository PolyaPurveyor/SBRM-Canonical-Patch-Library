#ifndef TPCPLANE_RENDER_H
#define TPCPLANE_RENDER_H
#include "sbrm/core/SBRM_Core.h"
#include "sbrm/geometry/TangentSurface.h"
// Tangent-Plane Canonical Patch (also called Parallel Planar Virtual Surface (PPVS)) with connector line + dots.
namespace sbrm
{
  struct TangentPlaneRender
  {
    // Owned CHAI3D objects
    chai3d::cMesh*        patch      = nullptr;
    chai3d::cShapeLine*   link       = nullptr;
    chai3d::cShapeSphere* dotProj    = nullptr;
    chai3d::cShapeSphere* dotOnPlane = nullptr;

    // Appearance / sizes
    double sideLen       = 0.03;
    double dotProjR = 0.0005;
    double dotPlaneR= 0.0005;

    chai3d::cColorf planeColor   = chai3d::cColorf(0.8f, 0.55f, 0.10f, 1.0f);
    chai3d::cColorf lineColor    = chai3d::cColorf(0.98f, 0.55f, 0.10f, 1.0f);
    chai3d::cColorf projDotColor = chai3d::cColorf(0.98f, 0.55f, 0.10f, 1.0f);
    chai3d::cColorf planeDotColor= chai3d::cColorf(0.12f, 0.74f, 0.72f, 1.0f);
    bool visible = false;

    // Setup / teardown
    inline void init(chai3d::cGenericObject* parent)
    {
      using namespace chai3d;

      if (!patch)
        {
          patch = new cMesh();
          int v0 = patch->newVertex(-0.5 * sideLen, -0.5 * sideLen, 0.0);
          int v1 = patch->newVertex( 0.5 * sideLen, -0.5 * sideLen, 0.0);
          int v2 = patch->newVertex( 0.5 * sideLen,  0.5 * sideLen, 0.0);
          int v3 = patch->newVertex(-0.5 * sideLen,  0.5 * sideLen, 0.0);

          patch->newTriangle(v0, v1, v2);
          patch->newTriangle(v0, v2, v3);
          patch->computeAllNormals();
          patch->setUseVertexColors(false);

          patch->m_material->setColorf(planeColor.getR(), planeColor.getG(),
                                       planeColor.getB(), planeColor.getA());
          patch->setHapticEnabled(false);

          if (parent) parent->addChild(patch);
        }

      if (!link)
        {
          link = new cShapeLine();
          link->m_colorPointA = lineColor;
          link->m_colorPointB = lineColor;
          link->setLineWidth(2.0);
          link->setHapticEnabled(false);
          if (parent) parent->addChild(link);
        }

      if (!dotProj)
        {
          dotProj = new cShapeSphere(dotProjR);
          dotProj->m_material->setColorf(projDotColor.getR(), projDotColor.getG(),
                                         projDotColor.getB(), projDotColor.getA());
          dotProj->setHapticEnabled(false);
          if (parent) parent->addChild(dotProj);
        }

      if (!dotOnPlane)
        {
          dotOnPlane = new cShapeSphere(dotPlaneR);
          dotOnPlane->m_material->setColorf(planeDotColor.getR(), planeDotColor.getG(),
                                            planeDotColor.getB(), planeDotColor.getA());
          dotOnPlane->setHapticEnabled(false);
          if (parent) parent->addChild(dotOnPlane);
        }

      visible = true;
    }  // alloc + attach
    
    inline void clear()
    {
      auto destroy = [](auto*& obj)
      {
        if (!obj) return;

        // Remove from scene graph (CHAI3D stores children as cGenericObject*)
        chai3d::cGenericObject* base = obj;
        if (auto* parent = base->getParent())
          parent->removeChild(base);

        delete obj;
        obj = nullptr;
      };

      destroy(patch);
      destroy(link);
      destroy(dotProj);
      destroy(dotOnPlane);
      visible = false;
    }
    // delete objects (optional)

    inline void setVisible()
    {
      if (patch)      patch->setShowEnabled(visible);
      if (link)       link->setShowEnabled(visible);
      if (dotProj)    dotProj->setShowEnabled(false);
      if (dotOnPlane) dotOnPlane->setShowEnabled(false);
    }
    // Sync from geometry state
    inline bool updateFromTangentPlane(const TangentPlane& tp)
    {
      using namespace chai3d;

      if (!tp.valid)
        return false;

      if (!patch || !link || !dotProj || !dotOnPlane)
        return false;

      // Pose from tangent plane frame
      cMat3 R = tp.rotation();
      patch->setLocalPos(tp.center);
      patch->setLocalRot(R);

      // Dots
      dotProj->setLocalPos(tp.projPoint);
      dotOnPlane->setLocalPos(tp.planeHit);

      // Connector line
      link->m_pointA = tp.planeHit;
      link->m_pointB = tp.projPoint;

      // Ensure visible
      visible = true;
      setVisible();
      return true;
    }


    // Tweaks
    inline void setPlaneSize(double edgeMeters)
    {
      sideLen = std::max(1e-5, edgeMeters);
      if (!patch) return;

      patch->clear();
      int v0 = patch->newVertex(-0.5 * sideLen, -0.5 * sideLen, 0.0);
      int v1 = patch->newVertex( 0.5 * sideLen, -0.5 * sideLen, 0.0);
      int v2 = patch->newVertex( 0.5 * sideLen,  0.5 * sideLen, 0.0);
      int v3 = patch->newVertex(-0.5 * sideLen,  0.5 * sideLen, 0.0);

      patch->newTriangle(v0, v1, v2);
      patch->newTriangle(v0, v2, v3);
      patch->computeAllNormals();
      patch->markForUpdate(false);
    }

    inline void setPlaneColor(const chai3d::cColorf& rgba)
    {
      planeColor = rgba;
      if (!patch) return;

      patch->m_material->setColorf(
                                   rgba.getR(), rgba.getG(), rgba.getB(), rgba.getA()
                                   );
      patch->m_material->setTransparencyLevel(1.0f - rgba.getA());
      patch->setUseTransparency(rgba.getA() < 1.0f);
    }

    inline void setLineColor(const chai3d::cColorf& c)
    {
      lineColor = c;
      if (link)
        {
          link->m_colorPointA = c;
          link->m_colorPointB = c;
        }
    }

    inline void setDotColors(const chai3d::cColorf& projC,
                             const chai3d::cColorf& planeC)
    {
      projDotColor  = projC;
      planeDotColor = planeC;

      if (dotProj)
        dotProj->m_material->setColorf(projC.getR(), projC.getG(), projC.getB(), projC.getA());
      if (dotOnPlane)
        dotOnPlane->m_material->setColorf(planeC.getR(), planeC.getG(), planeC.getB(), planeC.getA());
    }

    inline  void setDotSizes(double rProj, double rPlane)
    {
      dotProjR  = std::max(1e-5, rProj);
      dotPlaneR = std::max(1e-5, rPlane);

      if (dotProj)
        dotProj->setRadius(dotProjR);
      if (dotOnPlane)
        dotOnPlane->setRadius(dotPlaneR);
    }

  };
}//namespace sbrm

#endif

/*
	 protected:
	  // Geometry
	  chai3d::cMesh*        patch      = nullptr;  // square plane (2 tris)
	  chai3d::cShapeLine*   link       = nullptr;  // projected point ↔ plane-hit point
	  chai3d::cShapeSphere* dotProj    = nullptr;  // projected point marker
	  chai3d::cShapeSphere* dotOnPlane = nullptr;  // plane intersection marker

	  // Appearance / sizes
	  double  sideLen;                          // plane edge (m)
	  double  dotProjR;                        // projected-point radius
	  double  dotPlaneR;                        // plane-hit radius
	  chai3d::cColorf planeColor; // opaque teal 
	  chai3d::cColorf lineColor;     // orange
	  chai3d::cColorf projDotColor;     // turquoise
	  chai3d::cColorf planeDotColor;     // orange (match line)

	  // Create (once) and attach to parent
	  void ensureCreated(chai3d::cGenericObject* parent);

	  // Pose update:
	  //  - Plane tangent to end-effector sphere (center R_finger along nShared)
	  //  - Line from projected point to intersection with that plane
	  //  - Dots at projected point and plane intersection
	  bool updatePose(const chai3d::cVector3d& eeCenter, double eeRadius,const chai3d::cContactResult& contact);

	 public:
	  TPCPlane(chai3d::cGenericObject* parent, double sidelen = 0.03, double  dotprojr =0.0035,
		   double  dotplaner = 0.0035, chai3d::cColorf planecolor = chai3d::cColorf(0.12f,0.74f,0.72f,1.0f),
		   chai3d::cColorf linecolor = chai3d::cColorf(0.98f,0.55f,0.1f),
		   chai3d::cColorf projdotcolor = chai3d::cColorf(0.10f,0.85f,1.0f),
		   chai3d::cColorf planedotcolor =  chai3d::cColorf(0.98f,0.55f,1.0f))
	    {
	      setPlaneSize(sidelen);
	      setPlaneSize(dotprojr,dotplaner);

	      planeColor = planecolor; lineColor = linecolor;
	      projDotColor = projdotcolor; planeDotColor = planedotcolor;

	      ensureCreated(parent);
	    }
	  // One-call update (creates if needed)
	  bool update(chai3d::cGenericObject* parent,const chai3d::cVector3d& eeCenter,
		      double eeRadius,const chai3d::cContactResult& contact);

	  // Tweaks
	  void setPlaneSize(double edgeMeters);
	  void setPlaneColor(const chai3d::cColorf& rgba);
	  void setLineColor(const chai3d::cColorf& c);
	  void setDotColors(const chai3d::cColorf& projC, const chai3d::cColorf& planeC);
	  void setDotSizes(double rProj, double rPlane);
*/

/*
	void ensureCreated(cGenericObject* parent)
	{
	  if (!patch)
	    {
	      patch = new cMesh();
	      int v0 = patch->newVertex(-0.5*sideLen, -0.5*sideLen, 0.0),
		v1 = patch->newVertex( 0.5*sideLen, -0.5*sideLen, 0.0),
		v2 = patch->newVertex( 0.5*sideLen,  0.5*sideLen, 0.0),
		v3 = patch->newVertex(-0.5*sideLen,  0.5*sideLen, 0.0);
	      patch->newTriangle(v0, v1, v2);
	      patch->newTriangle(v0, v2, v3);
	      patch->computeAllNormals();
	      patch->setUseVertexColors(false);
	      patch->m_material->setColorf(planeColor.m_color[0], planeColor.m_color[1],
		                           planeColor.m_color[2], planeColor.m_color[3]);
	      //patch->m_material->setTransparencyLevel(1.0f - planeColor.m_color[3]);
	      //patch->setUseTransparency(planeColor.m_color[3] < 1.0f);
	      patch->setHapticEnabled(false);
	      if (parent) parent->addChild(patch);
	    }

	  if (!link)
	    {
	      link = new cShapeLine();
	      link->m_colorPointA = lineColor;
	      link->m_colorPointB = lineColor;
	      link->setLineWidth(2.0);
	      link->setHapticEnabled(false);
	      if (parent) parent->addChild(link);
	    }

	  if (!dotProj)
	    {
	      dotProj = new cShapeSphere(dotProjR);
	      dotProj->m_material->setColorf(planeDotColor.m_color[0], planeDotColor.m_color[1],
		                             planeDotColor.m_color[2], planeDotColor.m_color[3]);
	      dotProj->setHapticEnabled(false);
	      if (parent) parent->addChild(dotProj);
	    }

	  if (!dotOnPlane)
	    {
	      dotOnPlane = new cShapeSphere(dotPlaneR);
	      dotOnPlane->m_material->setColorf(planeDotColor.m_color[0], planeDotColor.m_color[1],
		                                planeDotColor.m_color[2], planeDotColor.m_color[3]);
	      dotOnPlane->setHapticEnabled(false);
	      if (parent) parent->addChild(dotOnPlane);
	    }
	  // If you ever added collision models on patch:
	  // patch->deleteCollisionDetector(true);  // nuke any triangle collision
	}

	bool updatePose(const cVector3d& eeCenter,
		        double eeRadius,
		        const cContactResult& contact)
	{
	  if (!patch || !link || !dotProj || !dotOnPlane)
	    return false;

	  // Shared direction from sphere center toward projected point
	  cVector3d nShared = contact.info.projectedPoint - eeCenter;
	  if (nShared.lengthsq() < 1e-12) nShared.set(0,0,1);
	  nShared.normalize();

	  // Tangent point (plane center) & plane normal
	  cVector3d planeCenter = eeCenter + nShared * eeRadius,
	    planeNormal = nShared,

	    // Make plane frame: (t1, t2, n)
	    up(0,0,1);
	  if (fabs(planeNormal.z()) > 0.9) up = cVector3d(1,0,0);
	  cVector3d t1 = cCross(up, planeNormal); t1.normalize();
	  cVector3d t2 = cCross(planeNormal, t1); t2.normalize();

	  cMatrix3d R; R.setCol0(t1); R.setCol1(t2); R.setCol2(planeNormal);
	  patch->setLocalPos(planeCenter);
	  patch->setLocalRot(R);

	  // Projected point dot
	  dotProj->setLocalPos(contact.info.projectedPoint);

	  // Intersection of the line (eeCenter → projectedPoint) with the plane
	  cVector3d lineDir = contact.info.projectedPoint - eeCenter;
	  double denom = cDot(planeNormal, lineDir);
	  cVector3d planeHit = planeCenter; // fallback
	  if (fabs(denom) > 1-12)
	    {
	      double t = cDot(planeNormal, planeCenter - eeCenter) / denom;
	      planeHit = eeCenter + t * lineDir;
	    }

	  // Plane-hit dot and connector line
	  dotOnPlane->setLocalPos(planeHit);
	  link->m_pointA = planeHit;
	  link->m_pointB = contact.info.projectedPoint;

	  // Ensure visible
	  patch->setShowEnabled(true);
	  link->setShowEnabled(true);
	  dotProj->setShowEnabled(true);
	  dotOnPlane->setShowEnabled(true);

	  return true;
	}

	bool update(cGenericObject* parent,
		    const cVector3d& eeCenter,
		    double eeRadius,
		    const cContactResult& contact)
	{
	  ensureCreated(parent);
	  return updatePose(eeCenter, eeRadius, contact);
	}

	void setPlaneSize(double edgeMeters)
	{
	  sideLen = std::max(1e-5, edgeMeters);
	  if (!patch) return;
	  patch->clear();
	  int v0 = patch->newVertex(-0.5*sideLen, -0.5*sideLen, 0.0),
	    v1 = patch->newVertex( 0.5*sideLen, -0.5*sideLen, 0.0),
	    v2 = patch->newVertex( 0.5*sideLen,  0.5*sideLen, 0.0),
	    v3 = patch->newVertex(-0.5*sideLen,  0.5*sideLen, 0.0);
	  patch->newTriangle(v0, v1, v2);
	  patch->newTriangle(v0, v2, v3);
	  patch->computeAllNormals();
	  patch->markForUpdate(false);
	}

	void setPlaneColor(const cColorf& rgba)
	{
	  planeColor = rgba;
	  if (!patch) return;
	  patch->m_material->setColorf(rgba.m_color[0], rgba.m_color[1],
		                       rgba.m_color[2], rgba.m_color[3]);
	  patch->m_material->setTransparencyLevel(1.0f - rgba.m_color[3]);
	  patch->setUseTransparency(rgba.m_color[3] < 1.0f);
	}

	void setLineColor(const cColorf& c)
	{ lineColor = c;
	  if (link)
	    {link->m_colorPointA=c; link->m_colorPointB=c; }
	}

	void setDotColors(const cColorf& projC, const cColorf& planeC)
	{
	  projDotColor = projC; planeDotColor = planeC;
	  if (dotProj)
	    dotProj->m_material->setColorf(planeDotColor.m_color[0], planeDotColor.m_color[1],
		                           planeDotColor.m_color[2], planeDotColor.m_color[3]);
	  if (dotOnPlane)
	    dotOnPlane->m_material->setColorf(planeDotColor.m_color[0], planeDotColor.m_color[1],
		                              planeDotColor.m_color[2], planeDotColor.m_color[3]);
	}

	void setDotSizes(double rProj, double rPlane)
	{
	  dotProjR = std::max(1e-5, rProj);
	  dotPlaneR= std::max(1e-5, rPlane);
	  if (dotProj)    dotProj->setRadius(dotProjR);
	  if (dotOnPlane) dotOnPlane->setRadius(dotPlaneR);
	}
*/

