#include "sbrm/geometry/CGALMeshInfo.h"
#include "sbrm/geometry/ChaiMeshInfo.h"
#include "sbrm/geometry/GeometryProjections.h"
namespace sbrm
{
  //------------------------------------------------------------------------------
  // Sphere
  //------------------------------------------------------------------------------
  cContactResult sphere_proj(chai3d::cShapeSphere* sphere, const cVec3& toolPos)
  {
    cContactResult result;
    cVec3 center = sphere->getGlobalPos(),dir = toolPos - center, normal   = cNormalize(dir);
    double    radius = sphere->getRadius();

    result.info.projectedPoint = center + normal*radius;
    result.info.surfaceNormal  = normal;
    return result;
  }

  //------------------------------------------------------------------------------
  // Ellipsoid
  //------------------------------------------------------------------------------
  cContactResult ellipsoid_proj(chai3d::cShapeEllipsoid* E, const cVec3& toolPos)
  {
    cContactResult result;

    cMat3 R  = E->getLocalRot(), RT = cTranspose(R);
    cVec3 C  = E->getGlobalPos();

    double a = E->getRadiusX(), b = E->getRadiusY(), c = E->getRadiusZ();

    cVec3 q  = toolPos - C, qL = RT*q, qScaled(qL.x()/a, qL.y()/b, qL.z()/c);
    if (qScaled.lengthsq() < 1e-18)
      {
        result.info.projectedPoint = C + R*cVec3(a,0,0);
        result.info.surfaceNormal  = R*cVec3(1,0,0);
        return result;
      }

    cVec3 dirScaled = cNormalize(qScaled), sL(a*dirScaled.x(), b*dirScaled.y(), c*dirScaled.z());
    result.info.projectedPoint = C + R*sL;

    cVec3 nL(2.0*qL.x()/(a*a), 2.0*qL.y()/(b*b), 2.0*qL.z()/(c*c));
    if (nL.lengthsq() < 1e-18) nL = cVec3(1,0,0);
    result.info.surfaceNormal = cNormalize(R*nL);
    return result;
  }

  //------------------------------------------------------------------------------
  // Torus
  //------------------------------------------------------------------------------
  cContactResult torus_proj(chai3d::cShapeTorus* T, const cVec3& toolPos)
  {
    cContactResult result;
    cMat3 R  = T->getLocalRot();
    cVec3 C  = T->getGlobalPos(),axis = R*cVec3(0,0,1);
    double Rmaj = T->getOuterRadius(), rmin = T->getInnerRadius();

    cVec3 v = toolPos - C, vPar  = axis * (v.dot(axis)), vPerp = v - vPar, perpu;
    double L = vPerp.length();

    if (L < 1e-12)
      {
        perpu = cNormalize(cCross(axis, cVec3(1,0,0)));
        if (perpu.lengthsq() < 1e-8) perpu = cNormalize(cCross(axis, cVec3(0,1,0)));
      }

    else
      perpu = (1.0/L)*vPerp;

    cVec3 q = C + perpu*Rmaj, radial = cNormalize(toolPos - q);

    result.info.projectedPoint = q + radial*rmin;
    result.info.surfaceNormal  = radial;
    return result;
  }


  //------------------------------------------------------------------------------
  // Box
  //------------------------------------------------------------------------------
  cVec3 getBoxFaceNormalAt(const chai3d::cShapeBox* box, const cVec3& worldPoint)
  {
    cMat3 R = box->getLocalRot(); //Rotation matrix
    cVec3 t = worldPoint - box->getGlobalPos(), //Translation
      p = chai3d::cTranspose(R)*t; // Transformation to local coordinates

    //Bounds of the box in local coordinates
    double ax = std::fabs(p.x()),
      ay = std::fabs(p.y()),
      az = std::fabs(p.z());

    cVec3 nLocal(0,0,0);
    if (ax >= ay && ax >= az) nLocal = cVec3((p.x() >= 0)? 1:-1, 0, 0); //The normal lies on the face on the local x-axis
    else if (ay >= ax && ay >= az) nLocal = cVec3(0, (p.y() >= 0)? 1:-1, 0);//The normal lies on the face on the local y-axis
    else nLocal = cVec3(0, 0, (p.z() >= 0)? 1:-1); //The normal lies on the face on the local z-axis

    return R*nLocal; // Transformation to world coordinates
  }

  cContactResult box_proj(chai3d::cShapeBox* box, const cVec3& toolPos)
  {
    cContactResult result;

    // Box pose (R takes local→world, we use Rᵀ to go world→local)
    cMat3 R  = box->getLocalRot();
    cVec3 C  = box->getGlobalPos(), pL = cTranspose(R) * (toolPos - C);

    // Half-extents
    double hx = 0.5 * box->getSizeX(),hy = 0.5 * box->getSizeY(),hz = 0.5 * box->getSizeZ();
    const double tol = 1e-12;

    // Clamp to the box in local space (closest point on/in the AABB)
    cVec3 qL(chai3d::cClamp(pL.x(), -hx, hx),
             chai3d::cClamp(pL.y(), -hy, hy),
             chai3d::cClamp(pL.z(), -hz, hz));

    // Projected point in world
    result.info.projectedPoint = C + R * qL;

    // Pick ONE face normal (no blending):
    // If inside, choose nearest face by smallest (extent - |pL|).
    // If outside, the clamped coord(s) at ±extent indicate the contacted face(s);
    // break ties by smallest penetration/gap.
    double gapX = hx - std::fabs(pL.x()),
      gapY = hy - std::fabs(pL.y()),
      gapZ = hz - std::fabs(pL.z());

    bool onX = (std::fabs(qL.x()) >= hx - tol),
      onY = (std::fabs(qL.y()) >= hy - tol),
      onZ = (std::fabs(qL.z()) >= hz - tol);

    // Candidate scores: smaller is better (closer to that face)
    double sX = onX ? std::max(0.0, -gapX) : gapX,
      sY = onY ? std::max(0.0, -gapY) : gapY,
      sZ = onZ ? std::max(0.0, -gapZ) : gapZ;

    // Choose smallest score
    cVec3 nL(0,0,0);
    if (sX <= sY && sX <= sZ)
      nL = cVec3((pL.x() >= 0.0 ? 1 : -1), 0, 0);
    else if (sY <= sX && sY <= sZ)
      nL = cVec3(0, (pL.y() >= 0.0 ? 1 : -1), 0);
    else
      nL = cVec3(0, 0, (pL.z() >= 0.0 ? 1 : -1));

    // World-space unit normal
    result.info.surfaceNormal = cNormalize(R * nL);
    return result;
  }

  cContactResult box_proj_blended(chai3d::cShapeBox* box, const cVec3& toolPos)
  {
    cContactResult result;

    // Local pose
    cMat3 R  = box->getLocalRot();
    cVec3 C  = box->getGlobalPos(),pL = cTranspose(R) * (toolPos - C);

    // Half-extents
    double hx = 0.5 * box->getSizeX(), hy = 0.5 * box->getSizeY(), hz = 0.5 * box->getSizeZ();

    // Clamp to box in local space
    cVec3 qL(chai3d::cClamp(pL.x(), -hx, hx),chai3d::cClamp(pL.y(), -hy, hy), chai3d::cClamp(pL.z(), -hz, hz));

    // Projected point (world)
    result.info.projectedPoint = C + R * qL;

    // ---- Sigmoidal blending of face normals ----
    // Face directions in local frame
    cVec3 nx((qL.x() >= 0) ? 1 : -1, 0, 0),
      ny(0, (qL.y() >= 0) ? 1 : -1, 0),
      nz(0, 0, (qL.z() >= 0) ? 1 : -1);

    // Normalized proximity to each face in [0,1]: 0 at center, 1 at face
    double px = hx > 0 ? std::fabs(qL.x()) / hx : 0.0,
      py = hy > 0 ? std::fabs(qL.y()) / hy : 0.0,
      pz = hz > 0 ? std::fabs(qL.z()) / hz : 0.0;

    // Sigmoid: grows slowly near center, rapidly near faces
    auto sigma = [](double x, double k = 10.0, double x0 = 0.5) -> double
    {
      // x in [0,1], x0 is midpoint, k controls steepness
      return 1.0 / (1.0 + std::exp(-k * (x - x0)));
    };

    double wx = sigma(px), wy = sigma(py), wz = sigma(pz);

    // Optional: sharpen/soften with exponent (>=1.0). 1.0 = none.
    double gamma = 1.0;
    wx = std::pow(wx, gamma);wy = std::pow(wy, gamma);wz = std::pow(wz, gamma);

    // Blend in local frame
    cVec3 nL = nx * wx + ny * wy + nz * wz;

    // Degenerate case: if inside and near center, fall back to dominant axis
    if (nL.lengthsq() < 1e-14)
      {
        // Choose the nearest face direction
        double ax = std::fabs(qL.x()), ay = std::fabs(qL.y()), az = std::fabs(qL.z());
        if (ax >= ay && ax >= az)       nL = nx;
        else if (ay >= ax && ay >= az)  nL = ny;
        else                            nL = nz;
      }

    else cNormalize(nL);

    // World normal
    result.info.surfaceNormal = cNormalize(R * nL);
    return result;
  }

  //------------------------------------------------------------------------------
  // Cylinder
  //------------------------------------------------------------------------------
  cContactResult cylinder_proj(chai3d::cShapeCylinder* cyl, const cVec3& toolPos)
  {
    cContactResult result;

    //Get the height and raddii of the cylinder
    double h  = cyl->getHeight(),
      r1 = cyl->getBaseRadius(),
      r2 = cyl->getTopRadius();

    //Top and botom of the cylinder in local coordinates
    cMat3 R = cyl->getLocalRot();
    cVec3 C = cyl->getGlobalPos(), p1 = C + R * cVec3(0,0,0), p2 = C + R * cVec3(0,0,h);

    //Get the axis and the axial normal
    cVec3 axis = p2 - p1;
    double    L    = axis.length();
    cVec3 aHat = (L > 0.0 ? axis / L : cVec3(0,0,1)); // unit axis

    // Axial clamp and anchor
    double t = chai3d::cClamp(cDot(toolPos - p1, aHat), 0.0, L);
    cVec3 aPt = p1 + t * aHat;

    // Side candidate (frustum side)
    double alpha   = (L > 0.0) ? (t / L) : 0.0;
    double r_side  = (1.0 - alpha) * r1 + alpha * r2;
    cVec3 radial = toolPos - aPt, radialDir;
    double    dR     = radial.length();
    if (dR > 1e-12) radialDir = radial / dR;
    else {
      radialDir = cCross(aHat, cVec3(1,0,0));
      if (radialDir.lengthsq() < 1e-8) radialDir = cCross(aHat, cVec3(0,1,0));
      radialDir.normalize();
    }
    cVec3 sidePt = aPt + radialDir * r_side;
    double    sideD2 = (toolPos - sidePt).lengthsq();

    // Base cap candidate
    cVec3 pBase = toolPos - cDot(toolPos - p1, aHat) * aHat, vBase = pBase - p1;
    double    dBase = vBase.length();
    cVec3 baseDir = (dBase > 1e-12) ? (vBase / dBase) : radialDir, basePt  = p1 + baseDir * chai3d::cMin(dBase, r1);
    double    baseD2  = (toolPos - basePt).lengthsq();

    // Top cap candidate
    cVec3 pTop = toolPos - cDot(toolPos - p2, aHat) * aHat, vTop = pTop - p2;
    double    dTop = vTop.length();
    cVec3 topDir = (dTop > 1e-12) ? (vTop / dTop) : radialDir, topPt  = p2 + topDir * chai3d::cMin(dTop, r2);
    double    topD2  = (toolPos - topPt).lengthsq();

    // Pick closest: base, top, or side
    if (baseD2 <= topD2 && baseD2 <= sideD2)
      {
        result.info.projectedPoint = basePt;
        result.info.surfaceNormal  = aHat;           // base normal
      }
    else if (topD2 <= baseD2 && topD2 <= sideD2)
      {
        result.info.projectedPoint = topPt;
        result.info.surfaceNormal  = -aHat;          // top normal
      }
    else
      {
        result.info.projectedPoint = sidePt;
        result.info.surfaceNormal  = radialDir;      // lateral normal
      }

    return result;
  }

  cContactResult cylinder_proj_blended(chai3d::cShapeCylinder* cyl, const cVec3& toolPos)
  {
    cContactResult result;

    double h  = cyl->getHeight(), r1 = cyl->getBaseRadius(), r2 = cyl->getTopRadius();

    cMat3 R = cyl->getLocalRot();
    cVec3 C = cyl->getGlobalPos(), p1 = C + R*cVec3(0,0,0), p2 = C + R*cVec3(0,0,h),
      delta = p2 - p1, deltaHat = cNormalize(delta);
    double delta2 = delta.lengthsq(), dist = (toolPos - p1).dot(delta);

    if (dist <= 0.0)
      {
        result.info.projectedPoint = closestOnDisc(toolPos, p1,  deltaHat, r1);
        result.info.surfaceNormal  = cNormalize(result.info.projectedPoint - p1);
        return result;
      }

    if (dist >= delta2)
      {
        result.info.projectedPoint = closestOnDisc(toolPos, p2, -deltaHat, r2);
        result.info.surfaceNormal  = cNormalize(result.info.projectedPoint - p2);
        return result;
      }

    // Along the side: interpolate radius and blend normals near caps
    double t      = dist/delta2, r = (1.0 - t)*r1 + t*r2;
    cVec3 aPt = p1 + t*delta, radial = toolPos - aPt, radialDir;
    double distAxis  = radial.length();

    if (distAxis < 1e-12)
      {
        cVec3 any = cCross(deltaHat, cVec3(1,0,0));
        if (any.lengthsq() < 1e-8) any = cCross(deltaHat, cVec3(0,1,0));
        radialDir = cNormalize(any);
      }

    else
      radialDir = (1.0/distAxis)*radial;

    double clampedR = chai3d::cMin(r, distAxis);
    result.info.projectedPoint = aPt + radialDir*clampedR;

    // Blend: cap normal near ends, radial normal near middle
    double blend = chai3d::cMin(t, 1.0 - t)*2.0; // 0 at ends, 1 at mid
    cVec3 capN = (t < 0.5 ? deltaHat : -deltaHat);
    result.info.surfaceNormal = cNormalize( (1.0 - blend)*capN + blend*radialDir );

    return result;
  }
  //------------------------------------------------------------------------------
  // Mesh (CHAI3D)
  //------------------------------------------------------------------------------

  cContactResult mesh_proj( const cMeshInfo& meshInfo, const cVec3& Q_world,
                            chai3d::cCollisionRecorder& recorder,const cContactInfo& prevInfo)
  {

    cContactResult result;
    result.info  = prevInfo;
    result.isNew = false;

    // Ensure an AABB detector exists on the multi-mesh
    auto* cd = meshInfo.multi_mesh->getCollisionDetector();
    if (!cd || !dynamic_cast<chai3d::cCollisionAABB*>(cd))
      meshInfo.multi_mesh->createAABBCollisionDetector(meshInfo.toolradius);

    // Collision settings for a spherical query at Q_world
    chai3d::cCollisionSettings settings;
    settings.m_checkForNearestCollisionOnly = true;
    settings.m_returnMinimalCollisionData   = false;
    settings.m_collisionRadius              = meshInfo.toolradius;

    // Run the query
    recorder.clear();
    meshInfo.multi_mesh->computeCollisionDetection(Q_world, Q_world, recorder, settings);

    auto& hit = recorder.m_nearestCollision;

    // Verify there was any triangle recorded
    if (!hit.m_triangles || hit.m_triangles->getNumElements() == 0)
      return result; // No new data; keep previous

    // Fresh data: CHAI3D provides world-space contact position and normal
    result.isNew = true;
    result.info.projectedPoint = hit.m_globalPos;
    result.info.surfaceNormal  = cNormalize(hit.m_globalNormal);
    return result;
  }
  //------------------------------------------------------------------------------
  // Mesh (CGAL)
  //------------------------------------------------------------------------------

  cContactResult mesh_proj_blended( const cCGALMeshInfo& cgInfo,const cVec3& Q_world,
                                    const cContactInfo&  prevInfo)
  {
    cContactResult out; out.info = prevInfo; out.isNew = false;
    if (!cgInfo.multi_mesh || cgInfo.multi_mesh->getNumMeshes() == 0)
      return out;

    // Use the SAME submesh that was used to build cgInfo.smesh (index 0 in your setup)
    chai3d::cMesh* sub = cgInfo.multi_mesh->getMesh(0);

    // Current submesh pose (LOCAL->WORLD)
    cMat3 R_LW = sub->getGlobalRot(), R_WL = cTranspose(R_LW);
    cVec3 T_LW = sub->getGlobalPos(), Q_local = R_WL * (Q_world - T_LW);

    // WORLD -> LOCAL

    // CGAL query in LOCAL coords (the AABB tree is LOCAL)
    auto qp = cgInfo.tree.closest_point_and_primitive(CGAL_Point3(Q_local.x(), Q_local.y(), Q_local.z()));
    CGAL_Point3  P_local_cgal = qp.first;
    CGAL_FaceIndex f          = qp.second;
    if (f == CGAL_SurfaceMesh::null_face())
      return out;

    uint triIdx = cgInfo.face_index[f];

    // Local point -> World point
    cVec3 P_local(P_local_cgal.x(), P_local_cgal.y(), P_local_cgal.z()), P_world = T_LW + R_LW * P_local;

    // Triangle vertices (LOCAL)
    auto& Tri = sub->m_triangles;
    uint i0 = Tri->getVertexIndex0(triIdx),
      i1 = Tri->getVertexIndex1(triIdx),
      i2 = Tri->getVertexIndex2(triIdx);

    cVec3 V0 = sub->m_vertices->getLocalPos(i0),
      V1 = sub->m_vertices->getLocalPos(i1),
      V2 = sub->m_vertices->getLocalPos(i2);

    // Barycentric on LOCAL tri
    double bu, bv, bw;
    cVec3 N_world;

    if (barycentricUVW(P_local, V0, V1, V2, bu, bv, bw)) {
      auto vNw = [&](unsigned int vid) {
        cVec3 nL = sub->m_vertices->getNormal(vid);
        cVec3 nW = R_LW * nL; nW.normalize(); return nW;
      };
      int zeros = (bu==0.0) + (bv==0.0) + (bw==0.0);
      if (zeros == 0) {
        N_world = bu*vNw(i0) + bv*vNw(i1) + bw*vNw(i2);
        N_world.normalize();
      } else if (zeros == 1) {
        unsigned int a,b; double wa,wb;
        if      (bw==0.0){a=i0;b=i1;wa=bu;wb=bv;}
        else if (bu==0.0){a=i1;b=i2;wa=bv;wb=bw;}
        else             {a=i2;b=i0;wa=bw;wb=bu;}
        double t = wa / (wa + wb + 1e-12);
        N_world = (1.0 - t)*vNw(a) + t*vNw(b);
        N_world.normalize();
      } else {
        // vertex case: average incident face normals in LOCAL, rotate to WORLD
        unsigned int vid = (bu>0.0? i0 : (bv>0.0? i1 : i2));
        cVec3 sumL(0,0,0);
        for (unsigned int fIdx : cgInfo.vertAdj[vid]) {
          unsigned int a = Tri->getVertexIndex0(fIdx);
          unsigned int b = Tri->getVertexIndex1(fIdx);
          unsigned int c = Tri->getVertexIndex2(fIdx);
          cVec3 A = sub->m_vertices->getLocalPos(a);
          cVec3 B = sub->m_vertices->getLocalPos(b);
          cVec3 C = sub->m_vertices->getLocalPos(c);
          cVec3 fnL =cCross(B-A, C-A); fnL.normalize();
          sumL += fnL;
        }
        N_world = R_LW * sumL; N_world.normalize();
      }
    } else {
      // degenerate: face normal in LOCAL -> WORLD
      cVec3 nL = cCross( V1 - V0, V2 - V0); nL.normalize();
      N_world = R_LW * nL; N_world.normalize();
    }

    out.isNew = true;
    out.info.projectedPoint = P_world;
    out.info.surfaceNormal  = N_world;
    return out;
  }
}//namespace sbrm
