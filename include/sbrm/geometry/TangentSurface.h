#ifndef TPCPLANE_H
#define TPCPLANE_H
#include "sbrm/core/SBRM_Core.h"

// Tangent-Plane Canonical Patch (also called Parallel Planar Virtual Surface (PPVS)) with connector line + dots.
namespace sbrm
{
	struct TangentPlane
	{
    //Geometry (world frame)
    cVec3 center,normal; //Plane center and unit normal
    cVec3 t1,t2; //Tangent axis 1 and 2
    //COntact-related points ()
    cVec3 projPoint,planeHit; //Projected Point and Plane Center along projected point normal

    //End-effector info
    cVec3 eeCenter; //End-effector
    double eeRadius = 0.0035;

    bool valid = false;

    inline void reset()
    {
      center.set(0,0,0);
      normal.set(0,0,1);
      t1.set(1,0,0);
      t2.set(0,1,0);

      projPoint.set(0,0,0);
      planeHit.set(0,0,0);

      eeCenter.set(0,0,0);
      eeRadius = 0.0;

      valid = false;

    }

    inline bool updateFromContact(const cVec3& eeCenter,
                                  const cContactInfo& contact)
    {
      projPoint = contact.projectedPoint;

      if (eeRadius <= 0.0)
        {
          reset();
          return false;
        }

      // Shared direction from sphere center toward projected point
      cVec3 nShared = projPoint - eeCenter;
      if (nShared.lengthsq() < 1e-12)
        {
          // fallback: use contact normal if nonzero, else +Z
          nShared = contact.surfaceNormal;
          if (nShared.lengthsq() < 1e-12)
            nShared.set(0,0,1);
        }
      nShared.normalize();

      // Plane center & normal
      normal = nShared;
      center = eeCenter + normal * eeRadius;

      // Build tangent frame (t1, t2, n)
      cVec3 up(0,0,1);
      if (std::fabs(normal.z()) > 0.9)
        up.set(1,0,0);

      t1 = cCross(up, normal);
      if (t1.lengthsq() < 1e-12)
        t1.set(1,0,0);
      t1.normalize();

      t2 = cCross(normal, t1);
      if (t2.lengthsq() < 1e-12)
        t2.set(0,1,0);
      t2.normalize();

      // Intersection of line (eeCenter → projPoint) with the plane
      cVec3 lineDir = projPoint - eeCenter;
      double denom  = cDot(normal, lineDir);
      planeHit      = center; // fallback

      if (std::fabs(denom) > 1e-12)
        {
          double t = cDot(normal, center - eeCenter) / denom;
          planeHit = eeCenter + t * lineDir;
        }

      valid = true;
      return true;
    }

    inline cMat3 rotation() const  // build R = [t1 t2 n]
    {
	    cMat3 R;
      R.setCol0(t1);
      R.setCol1(t2);
      R.setCol2(normal);
      return R;
    }


    inline void updateFromTargetTPCC(const TangentPlane& target, double tpcc)
    {
      if (!target.valid)
        return;

      if (tpcc < 0.0)
        tpcc = 0.0;

      if (tpcc > 1.0)
        tpcc = 1.0;

      cVec3 xPrev = center;
      bool hadState = valid;

      *this = target;

      if (hadState)
        center = ((1.0 - tpcc) * xPrev) + (tpcc * target.center);
    }

	};
}//namespace sbrm

#endif
