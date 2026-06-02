#include "sbrm/geometry/SceneGeometryUtils.h"
using namespace chai3d;

namespace sbrm
{
	bool computeGlobalBounds(cMultiMesh* mm, cVector3d& bmin, cVector3d& bmax)
	{
	  bmin = cVector3d( 1e30,  1e30,  1e30);
	  bmax = cVector3d(-1e30, -1e30, -1e30);
	  if (!mm)
	    return false;

	  unsigned M = mm->getNumMeshes();
	  for (unsigned m = 0; m < M; ++m)
	    {
	      cMesh* sub = mm->getMesh(m);
	      if (!sub) continue;

	      sub->computeGlobalPositions(true);
	      auto& V = sub->m_vertices;
	      unsigned nV = sub->getNumVertices();
	      cMatrix3d R = sub->getGlobalRot();
	      cVector3d T = sub->getGlobalPos();

	      for (unsigned i = 0; i < nV; ++i)
		{
		  cVector3d Pg = T + R * V->getLocalPos(i);
		  if (Pg.x() < bmin.x()) bmin.x(Pg.x());
		  if (Pg.y() < bmin.y()) bmin.y(Pg.y());
		  if (Pg.z() < bmin.z()) bmin.z(Pg.z());
		  if (Pg.x() > bmax.x()) bmax.x(Pg.x());
		  if (Pg.y() > bmax.y()) bmax.y(Pg.y());
		  if (Pg.z() > bmax.z()) bmax.z(Pg.z());
		}
	    }
	  return true;
	}

	bool computeGlobalBoundsNonMesh(cGenericObject* obj, cVector3d& outMin, cVector3d& outMax)
	{
	    if (!obj) return false;

	    double BIG = 1e30;
	    cVector3d bmin( BIG,  BIG,  BIG);
	    cVector3d bmax(-BIG, -BIG, -BIG);
	    bool any = false;

	    auto grow = [&](const cVector3d& p)
	    {
		if (p.x() < bmin.x()) bmin.x(p.x());
		if (p.y() < bmin.y()) bmin.y(p.y());
		if (p.z() < bmin.z()) bmin.z(p.z());
		if (p.x() > bmax.x()) bmax.x(p.x());
		if (p.y() > bmax.y()) bmax.y(p.y());
		if (p.z() > bmax.z()) bmax.z(p.z());
		any = true;
	    };

	    auto toWorld = [&](cGenericObject* o, const cVector3d& pLocal)
	    {
		return o->getGlobalRot() * pLocal + o->getGlobalPos();
	    };

	    // Sphere
	    if (auto* s = dynamic_cast<cShapeSphere*>(obj))
	      {
		cVector3d c = s->getGlobalPos();
		double r = s->getRadius();
		grow(c - cVector3d(r, r, r));
		grow(c + cVector3d(r, r, r));
	      }
	    // Box
	    else if (auto* b = dynamic_cast<cShapeBox*>(obj))
	      {
		double hx = 0.5 * b->getSizeX(),
		  hy = 0.5 * b->getSizeY(),
		  hz = 0.5 * b->getSizeZ();
		cVector3d corners[8] =
		  {
		    {+hx,+hy,+hz}, {+hx,+hy,-hz}, {+hx,-hy,+hz}, {+hx,-hy,-hz},
		    {-hx,+hy,+hz}, {-hx,+hy,-hz}, {-hx,-hy,+hz}, {-hx,-hy,-hz}
		  };
		for (int i=0;i<8;++i) grow(toWorld(b, corners[i]));
	      }
	    // Cylinder (aligned with local Z)
	    else if (auto* c = dynamic_cast<cShapeCylinder*>(obj))
	      {
		double r  = std::max(c->getTopRadius(), c->getBaseRadius()),
		  hz = 0.5 * c->getHeight();
		cVector3d corners[8] =
		  {
		    {+r,+r,+hz}, {+r,+r,-hz}, {+r,-r,+hz}, {+r,-r,-hz},
		    {-r,+r,+hz}, {-r,+r,-hz}, {-r,-r,+hz}, {-r,-r,-hz}
		  };
		for (int i=0;i<8;++i) grow(toWorld(c, corners[i]));
	      }
	  // ---- Ellipsoid (axes-aligned in local; use radii along X/Y/Z) ----
	    else if (auto* e = dynamic_cast<cShapeEllipsoid*>(obj))
	      {
	      double rx = e->getRadiusX(),
		ry = e->getRadiusY(),
		rz = e->getRadiusZ();
		cVector3d corners[8] =
		  {
		    {+rx,+ry,+rz}, {+rx,+ry,-rz}, {+rx,-ry,+rz}, {+rx,-ry,-rz},
		    {-rx,+ry,+rz}, {-rx,+ry,-rz}, {-rx,-ry,+rz}, {-rx,-ry,-rz}
		  };
		for (int i=0;i<8;++i) grow(toWorld(e, corners[i]));
	      }
	    // ---- Torus (ring around local Z; outer radius in XY, tube radius in Z) ----
	    else if (auto* t = dynamic_cast<cShapeTorus*>(obj))
	      {
		double rInner = t->getInnerRadius(),   // ring radius R - tube radius r
		  rOuter = t->getOuterRadius(),   // ring radius R + tube radius r
		  rTube  = 0.5 * (rOuter - rInner),
		  rXY    = rOuter;                // max XY extent

		cVector3d corners[8] =
		  {
		    {+rXY,+rXY,+rTube}, {+rXY,+rXY,-rTube}, {+rXY,-rXY,+rTube}, {+rXY,-rXY,-rTube},
		    {-rXY,+rXY,+rTube}, {-rXY,+rXY,-rTube}, {-rXY,-rXY,+rTube}, {-rXY,-rXY,-rTube}
		  };
		for (int i=0;i<8;++i) grow(toWorld(t, corners[i]));
	      }

	    // Line segment
	    else if (auto* ln = dynamic_cast<cShapeLine*>(obj))
	      {
		grow(toWorld(ln, ln->m_pointA));
		grow(toWorld(ln, ln->m_pointB));
	      }
	    else
	      return false; // unsupported type here (meshes intentionally excluded)

	    if (!any) return false;
	    outMin = bmin;
	    outMax = bmax;
	    return true;
	}

	cGenericObject* morphToPrimitive(cGenericObject* obj,PrimitiveKind kind,
		                                double p0, double p1, double p2)
	{
	  if (!obj)
	    return nullptr;

	  // Save current placement & parent
	  cGenericObject* parent = obj->getParent();
	  cVector3d pos = obj->getLocalPos();
	  cMatrix3d rot = obj->getLocalRot();

	  // Create the new primitive (use setters when ctor signatures vary across versions)
	  cGenericObject* out = nullptr;

	  switch (kind)
	    {
	    case PRIM_SPHERE:
	      {
		// p0 = radius
		double r = (p0 > 0.0 ? p0 : 0.001);
		auto* s = new cShapeSphere(r);
		out = s;
	      }
	      break;

	    case PRIM_BOX:
	      {
		// p0 = sizeX, p1 = sizeY (defaults to p0), p2 = sizeZ (defaults to p0)
		double sx = (p0 > 0.0 ? p0 : 0.001),
		  sy = (p1 > 0.0 ? p1 : sx),
		  sz = (p2 > 0.0 ? p2 : sx);
		auto* b = new cShapeBox(sx, sy, sz);
		out = b;
	      }
	      break;

	    case PRIM_CYLINDER:
	      {
		// p0 = height, p1 = baseRadius, p2 = topRadius (defaults to p1)
		double h  = (p0 > 0.0 ? p0 : 0.001),
		  rb = (p1 > 0.0 ? p1 : 0.001),
		  rt = (p2 > 0.0 ? p2 : rb);
		// Create with small defaults then set sizes (API-stable)
		auto* c = new cShapeCylinder(0.001, 0.001, 0.001);
		c->setHeight(h);
		c->setBaseRadius(rb);
		c->setTopRadius(rt);
		out = c;
	      }
	      break;

	    case PRIM_CONE:
	      {
		// p0 = height, p1 = baseRadius
		double h  = (p0 > 0.0 ? p0 : 0.001),
		  rb = (p1 > 0.0 ? p1 : 0.001);
		// Use cylinder with topRadius = 0 to represent a cone (widely compatible)
		auto* c = new cShapeCylinder(0.001, 0.001, 0.0);
		c->setHeight(h);
		c->setBaseRadius(rb);
		c->setTopRadius(0.0);
		out = c;
	      }
	      break;

	    case PRIM_TORUS:
	      {
		// p0 = innerRadius, p1 = outerRadius
		double rInner = (p0 > 0.0 ? p0 : 0.001),
		  rOuter = (p1 > rInner ? p1 : rInner + 0.001);
		// Prefer ctor if available; otherwise set via setters
		auto* t = new cShapeTorus(rInner, rOuter);
		// If your version lacks that ctor, uncomment:
		// auto* t = new cShapeTorus(0.01, 0.02);
		// t->setInnerRadius(rInner); t->setOuterRadius(rOuter);
		out = t;
	      }
	      break;

	    case PRIM_ELLIPSOID:
	      {
		// p0 = radiusX, p1 = radiusY (defaults to p0), p2 = radiusZ (defaults to p0)
		double rx = (p0 > 0.0 ? p0 : 0.001),
		  ry = (p1 > 0.0 ? p1 : rx),
		  rz = (p2 > 0.0 ? p2 : rx);
		// Prefer ctor if available; otherwise set via setters
		auto* e = new cShapeEllipsoid(rx, ry, rz);
		// If your version lacks that ctor, uncomment:
		// auto* e = new cShapeEllipsoid(0.001,0.001,0.001);
		// e->setRadiusX(rx); e->setRadiusY(ry); e->setRadiusZ(rz);
		out = e;
	      }
	      break;

	    default:
	      return nullptr;
	    }

	  if (!out)
	    return nullptr;

	  // Preserve pose
	  out->setLocalPos(pos);
	  out->setLocalRot(rot);

	  // Replace in the scene graph
	  if (parent)
	    {
	      // Insert new as child at same parent
	      parent->addChild(out);
	      // Remove and delete old node
	      parent->removeChild(obj);
	      delete obj;
	    }

	  return out;
	}

	cMesh* makeWireOverlay(cWorld* world, cMesh* shadedSubmesh, double offsetEps)
	{
	    if (!world || !shadedSubmesh)
	      return nullptr;

	    // Clone geometry
	    cMesh* wire = new cMesh();
	    shadedSubmesh->copy(wire);   // copies vertices/triangles

	    // We want only the edges rendered on this overlay
	    wire->setShowTriangles(false);
	    wire->setShowEdges(true);

	    // Thinner or thicker facet lines
	    wire->setEdgeLineWidth(1.0);

	    // Color the edges (dark gray)
	    wire->m_material->setColorf(0.08f, 0.08f, 0.08f, 1.0f);

	    // Slightly offset the overlay along vertex normals to avoid z-fighting
	    wire->computeAllNormals();
	    uint nV = wire->getNumVertices();
	    for (uint i = 0; i < nV; ++i)
	      {
		cVector3d p = wire->m_vertices->getLocalPos(i),
		  n = wire->m_vertices->getNormal(i);
		// If no normal, leave as-is
		if (n.lengthsq() > 1e-18)
		  {
		    n.normalize();
		    wire->m_vertices->setLocalPos(i, p + offsetEps * n);
		  }
	      }

	    wire->markForUpdate(false);

	    // Attach alongside the shaded mesh
	    cGenericObject* parent = shadedSubmesh->getParent();
	    if (!parent) parent = world;
	    parent->addChild(wire);

	    return wire;
	}

	cDirectionalLight* addKeyLight(cWorld* world, cCamera* camera)
	{
	  if (!world) return nullptr;
	  auto* light = new cDirectionalLight(world);
	  world->addChild(light);

	  light->setEnabled(true);
	  light->setDir(-1.0, -0.7, -0.4);  // key direction
	  light->m_ambient.set(0.2f, 0.2f, 0.2f);
	  light->m_diffuse.set(0.9f, 0.9f, 0.9f);
	  light->m_specular.set(0.8f, 0.8f, 0.8f);

	  // optional “headlight” from camera:
	  if (camera)
	    {
	      auto* camLight = new cSpotLight(world);
	      camera->addChild(camLight);
	      camLight->setEnabled(true);
	      camLight->setLocalPos(0,0,0);
	      camLight->setDir(0,0,-1);      // along camera forward
	      camLight->setCutOffAngleDeg(45);
	      camLight->m_ambient.set(0.05f,0.05f,0.05f);
	      camLight->m_diffuse.set(0.6f,0.6f,0.6f);
	      camLight->m_specular.set(0.5f,0.5f,0.5f);
	    }
	  return light;
	}

} //namespace sbrm
