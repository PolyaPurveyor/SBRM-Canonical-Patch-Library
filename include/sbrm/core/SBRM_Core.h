#ifndef SBRM_CORE_H
#define SBRM_CORE_H
#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <functional>
#include <limits>
#include <stdexcept>
#include <vector>
#include <unordered_map>
#include <unordered_set>

#include <CGAL/Simple_cartesian.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/AABB_tree.h>
#include <CGAL/AABB_face_graph_triangle_primitive.h>
#include <CGAL/AABB_traits_3.h>
#include <Eigen/Eigen>
#include "chai3d.h"
#define same_sign(v1, v2) (v1 >= 0) == (v2 >= 0)
// Helper functions for use with the HapticScene library

/*Core Types*/

namespace sbrm
{
  using eVec2 = Eigen::Vector2d;
	using eMat2 = Eigen::Matrix2d;
  using eVec3 = Eigen::Vector3d;
	using eMat3 = Eigen::Matrix3d;
  using eVecX = Eigen::VectorXd;
  using eMatX = Eigen::MatrixXd;
  using eQuat = Eigen::Quaterniond;
  using eTrans = Eigen::Matrix4d;
  // etc…
  // CHAI vector alias if you want shorthand
	using cVec3 = chai3d::cVector3d;
  using cMat3 = chai3d::cMatrix3d;
  using cQuat = chai3d::cQuaternion;
  using cTrans = chai3d::cTransform;

  using CGAL_Kernel       = CGAL::Simple_cartesian<double>;
  using CGAL_Point3       = CGAL_Kernel::Point_3;
  using CGAL_Vector3      = CGAL_Kernel::Vector_3;
  using CGAL_SurfaceMesh  = CGAL::Surface_mesh<CGAL_Point3>;
  using CGAL_Primitive    = CGAL::AABB_face_graph_triangle_primitive<CGAL_SurfaceMesh>;
  using CGAL_Traits       = CGAL::AABB_traits_3<CGAL_Kernel, CGAL_Primitive>;
  using CGAL_AABBTree     = CGAL::AABB_tree<CGAL_Traits>;
  using CGAL_VertexIndex  = CGAL_SurfaceMesh::Vertex_index;
  using CGAL_HalfedgeIndex    = CGAL_SurfaceMesh::Halfedge_index;
  using CGAL_EdgeIndex    = CGAL_SurfaceMesh::Edge_index;
  using CGAL_FaceIndex    = CGAL_SurfaceMesh::Face_index;

  struct cContactInfo
  {
    cVec3 projectedPoint;
    cVec3 surfaceNormal;
  };

  struct cContactResult
  {
    cContactInfo info;
    bool isNew = true; // true by default
  };

} // namespace sbrm

namespace sbrm::constants
{
	inline constexpr double eps_distance = 1e-6;
	inline constexpr double eps_angle    = 1e-6;
	inline constexpr double eps_normal   = 1e-8;
  //Hard-coding the constants to the same values as their CHAI3D equivalents
  inline constexpr double TAU = 6.28318530717958647692;
  inline constexpr double PI  = 3.14159265358979323846;
  inline constexpr double HALF_PI = 1.57079632679489661923;
  inline constexpr double DEG2RAD = 0.01745329252;
  inline constexpr double RAD2DEG = 57.2957795131;
  inline constexpr double DOUBLE_TINY = 1e-49;
  inline constexpr double DOUBLE_SMALL = 0.000000001;
    //! Biggest value for a double.
#ifdef DBL_MAX
  inline constexpr double DOUBLE_LARGE   = DBL_MAX;
#else
  inline constexpr double DOUBLE_LARGE  = 1e+49;
#endif

  //! Biggest value for a float.
#ifdef FLOAT_MAX
  inline constexpr double DOUBLE_LARGE_FLOAT  = FLOAT_MAX;
#else
  inline constexpr double DOUBLE_LARGE_FLOAT = 1e37;
#endif
} // namespace sbrm::constants

enum PrimitiveKind
  {
    PRIM_SPHERE = 0,
    PRIM_BOX,
    PRIM_CYLINDER,
    PRIM_CONE,       // implemented as cylinder with topRadius=0
    PRIM_TORUS,
    PRIM_ELLIPSOID
  };

/*Core Math*/
// Calculates the gcd of two integers
inline int gcd_func(int a, int b)
{
  if (b == 0)
    return a;

  else
    return gcd_func(b, a % b);
}
//------------------------------------------------------------------------------
// Helpers
//------------------------------------------------------------------------------

namespace sbrm
{
  inline cVec3 projectPointOnPlane(const cVec3& p,const cVec3& planePoint, const cVec3& planeNormal)
  {
    cVec3 n = cNormalize(planeNormal);
    return p - n * ((p - planePoint).dot(n));
  }

  inline cVec3 closestOnDisc(const cVec3& p, const cVec3& center,const cVec3& normal, double radius)
  {
    cVec3 n = cNormalize(normal), pProj = projectPointOnPlane(p, center, n), perp = pProj - center;
    double perp_dist = perp.lengthsq();
    if (perp_dist <= radius*radius || perp_dist <= 1e-18) return (perp_dist <= 1e-18) ? center : pProj;
    return center + cNormalize(perp)*radius;
  }


	inline double clamp(double x, double lo, double hi) {return x < lo ? lo : (x > hi ? hi : x);}

  inline cVec3 clampAlong(const cVec3& norm_hat, const cVec3& force,double F_max)
  {
    double fnorm = cDot(force,norm_hat);
    fnorm = clamp(fnorm,-F_max,F_max);
    return fnorm*norm_hat;
  }

  

	inline double lerp(double a, double b, double t) {return a + t * (b - a);}

  inline cVec3 safeNormalize(const cVec3& v, const cVec3& fallback = cVec3(0,0,1))
	{
    double n2 = v.lengthsq();
    if (n2 < 1e-18) return fallback;
    cVec3 out = v;
    out.normalize();
    return out;
	}


 inline eVec2 rotate_2D(eVec2 p, eVec2 o, double rads) 
  {
    eMat2 R;
    R << cos(rads), -sin(rads), sin(rads), cos(rads);
    eVec2 x(p[0] - o[0], p[1] - o[1]), O_vec(o[0], o[1]);
    eVec2 A = R * x + O_vec;

    eVec2 result = (eVec2){A(0), A(1)};
    return result;
  }

  // Perpendicular Dot Product:
  //  Calculates the area of a parallelogram of three points
  //  Same as 2*triangleArea(a,b,c) (The area of the triangle formed by the three
  //  points times 2)
  inline double pdp(eVec2 l_init, eVec2 l_end,eVec2 p_pos) 
  {
    return ((l_init[0] - p_pos[0]) * (l_end[1] - p_pos[1]) -
            (l_init[1] - p_pos[1]) * (l_end[0] - p_pos[0]));
  }

  // Creaete a small epsilon nighborhood around a point/line give two
  // eVec2 objects v0 and v1
 inline double epsilon(eVec2 v0, eVec2 v1)
  {
    int dx = v1[0] - v0[0];
    int dy = v1[1] - v0[1];
    double epsilon = 0.0001 * (dx * dx + dy * dy);
    return epsilon;
  }

  // Determines whether a point is within an epsilon neighborhood of a line
  //(In doubleing-point terms, whether a point is on a line)
  inline bool PonL_PDP(eVec2 l_init, eVec2 l_end, eVec2 p_pos)
  {return (std::abs(pdp(l_init, l_end, p_pos)) < epsilon(l_init, l_end));}

  // Determines whether a point is within an epsilon neighborhood of a line
  // segment using the vector cross product (perpendicular dot product)
  inline bool PoLS_PDP(eVec2 l_init, eVec2 l_end,eVec2 p_pos) 
  {
    if (!((l_init[0] <= p_pos[0] <= l_end[0]) || (l_end[0] <= p_pos[0] <= l_init[0])))
      return false;

    if (!((l_init[1] <= p_pos[1] <= l_end[1]) || (l_end[1] <= p_pos[1] <= l_init[1])))
      return false;

    return PonL_PDP(l_init, l_end, p_pos);
  }

  // Using the dor product to determine if a projected point is on a line segment
  inline bool PPonLS(eVec2 l_init, eVec2 l_end,eVec2 p_pos) 
  {
    eVec2 e1 = l_end - l_init;
    double recArea = e1.dot(e1);

    eVec2 e2 = p_pos - l_init;
    double dot_prod = e1.dot(e2);

    return (dot_prod >= 0 && dot_prod <= recArea);
  }

  // Get the xy coordinates of the projected point on the line
  inline eVec2 getPPoL(eVec2 l_init, eVec2 l_end, eVec2 p_pos) 
  {
    eVec2 e1 = l_end - l_init;
    eVec2 e2 = p_pos - l_init;
    double e1_e2_dot = e1.dot(e2);

    double len_e1 = sqrt(e1.dot(e1));
    double len_e2 = sqrt(e2.dot(e2));
    double cos_e2 = e1_e2_dot / (len_e1 * len_e2);
    double proj_e1 = cos_e2 * len_e2;

    eVec2 proj_point = l_init + (proj_e1 * e1 / len_e1);
    return proj_point;
  }

  // Same as above but with some simplifications that optimizae the calculation
  inline eVec2 getPPoLFast(eVec2 l_init, eVec2 l_end,eVec2 p_pos) 
  {
    eVec2 e1 = l_end - l_init;
    eVec2 e2 = p_pos - l_init;
    double dot_12 = e1.dot(e2);

    double lensquare_e1 = e1.dot(e1);

    eVec2 proj_point = l_init + (dot_12 * e1 / lensquare_e1);
    return proj_point;
  }

  // Determines the distance squared and the distance between two points
  inline double center_distance_square(eVec2 pointA, eVec2 pointB) {return (std::pow(pointA[0] - pointB[0], 2) +std::pow(pointA[1] - pointB[1], 2));}
  inline double center_distance(eVec2 pointA, eVec2 pointB) {return sqrt(center_distance_square(pointA, pointB));}

  // Tests wheteher two circles have collided with each other
  // //and calculates the collision point(s), if true
  inline bool circle_collision(eVec2 centerA, eVec2 centerB,
                        double radiusA, double radiusB,
                        std::vector<eVec2> &result_point)
  {
    double totalradius_square = std::pow(radiusA + radiusB, 2);
    double dist_AB = center_distance_square(centerA, centerB);
    double eps = epsilon(centerA, centerB);
    if (dist_AB <= totalradius_square + eps) 
      {
        if ((dist_AB < std::abs(radiusA - radiusB)) ||
            (dist_AB == 0 && (radiusA == radiusB + eps || radiusB == radiusA + eps)))
          {
            if (!result_point.empty())
              result_point.clear();
          }

        else 
          {
            eVec2 P0, P1, P2;
            double r0, r1;
            if (radiusA > radiusB) 
              {
                P0 = centerA;
                P1 = centerB;
                r0 = radiusA;
                r1 = radiusB;
              }

            else 
              {
                P0 = centerB;
                P1 = centerA;
                r0 = radiusB;
                r1 = radiusA;
              }
            double d = dist_AB;
            double a = (r0 * r0 - r1 * r1 + d * d) / (2 * d);
            double h = sqrt(r0 * r0 - a * a);

            P2 = (eVec2){P0[0] + (a / d) * (P1[0] - P0[0]),
                         P0[1] + (a / d) * (P1[1] - P0[1])};
            result_point.push_back((eVec2){P2[0] + (h / d) * (P1[1] - P0[1]),
                                           P2[1] - (h / d) * (P1[0] - P0[0])});
            result_point.push_back((eVec2){P2[0] - (h / d) * (P1[1] - P0[1]),
                                           P2[1] + (h / d) * (P1[0] - P0[0])});
          }
        return true;
      } 
    else
      return false;
  }

  // Tests wheteher two line segments have collided with each other
  // //and calculates the collision point, if true
  inline bool line_collision(eVec2 l1_s, eVec2 l1_e, eVec2 l2_s, eVec2 l2_e,std::vector<eVec2> &result_point) 
  {
    double a1 = l1_e[1] - l1_s[1];
    double b1 = l1_e[0] - l1_s[0];
    double a2 = l2_e[1] - l2_s[1];
    double b2 = l2_e[0] - l2_s[0];

    double c1 = a1 * l1_s[0] + b1 * l1_s[1];
    double c2 = a2 * l2_s[0] + b2 * l2_s[1];

    double det = a1 * b2 - a2 * b1;

    if (det != 0) 
      {
        double x = (b2 * c1 - b1 * c2) / det;
        double y = (a2 * c1 - a1 * c2) / det;
        if (x >= std::min(l1_s[0], l1_e[0]) && x <= std::max(l1_s[0], l1_e[0]) &&
            x >= std::min(l2_s[0], l2_e[0]) && x <= std::max(l2_s[0], l2_e[0]) &&
            y >= std::min(l1_s[1], l1_e[1]) && y <= std::max(l1_s[1], l1_e[1]) &&
            y >= std::min(l2_s[1], l2_e[1]) && y <= std::max(l2_s[1], l2_e[1])) 
          {
            result_point.push_back((eVec2){x, y});
            return true;
          }
      }
    return false;
  }

  // Tests wheteher a line segment and a circle have collided with each other
  // //and calculates the collision point, if true
  inline bool circle_line_collision(eVec2 l_init, eVec2 l_end,eVec2 circ_c, double radius,std::vector<eVec2> &result_point) 
  {
    eVec2 sol1, sol2, l_prox = getPPoLFast(l_init, l_end, circ_c);
    if ((center_distance(l_prox, circ_c) <= radius +
         epsilon(circ_c, l_prox)) && (PPonLS(l_init, l_end, circ_c)))
      {
        double a = center_distance_square(l_init, l_end);
        double b = 2 * ((l_end[0] - l_init[0]) * (l_init[0] - circ_c[0]) +
                        (l_end[1] - l_init[1]) * (l_init[1] - circ_c[1]));
        double c = circ_c[0] * circ_c[0] + l_init[0] * l_init[0] +
          circ_c[1] * circ_c[1] + l_init[1] * l_init[1] -
          2 * (circ_c[0] * l_init[0] + circ_c[1] * l_init[1]) -
          radius * radius;

        double mu1 = (-b + sqrt(b * b - 4 * a * c)) / (2 * a);
        sol1 = l_init + mu1 * (l_end - l_init);
        result_point.push_back(sol1);

        double mu2 = (-b - sqrt(b * b - 4 * a * c)) / (2 * a);
        sol2 = l_init + mu2 * (l_end - l_init);
        result_point.push_back(sol2);

        return true;
      }

    return false;
  }

  // Determines whether a point is inside a convex polygon using a ray-casting
  // algorithm If there are an even number of intersections of the ray starting at
  // the point and the polygon, it is outside. Otherwise it is on the inside.
  inline bool PoinP(const std::vector<eVec2> &polygon, const eVec2 &point) 
  {
    // Number of vertices in the polygon
    int n = polygon.size();
    // Count of intersections
    int count = 0;

    // Iterate through each edge of the polygon
    for (int i = 0; i < n; i++) 
      {
        eVec2 p1 = polygon[i];
        // Ensure the last point connects to the first point
        eVec2 p2 = polygon[(i + 1) % n];

        // Check if the point's y-coordinate is within the
        // edge's y-range and if the point is to the left of
        // the edge
        if ((point[1] > std::min(p1[1], p2[1])) &&
            (point[1] <= std::max(p1[1], p2[1])) &&
            (point[0] <= std::max(p1[0], p2[0]))) 
          {
            // Calculate the x-coordinate of the
            // intersection of the edge with a horizontal
            // line through the point
            double xIntersect = (point[1] - p1[1]) * (p2[0] - p1[0]) / (p2[1] - p1[1]) + p1[0];
            // If the edge is vertical or the point's
            // x-coordinate is less than or equal to the
            // intersection x-coordinate, increment count
            if (p1[0] == p2[0] || point[0] <= xIntersect) 
              count++;
    
          }
      }
    // If the number of intersections is odd, the point is
    // inside the polygon
    return (count % 2 == 1);
  }

  // Generate the normal to a plane defined by (at least) 3 points
  inline eVec3 norm_pl(const std::vector<eVec3> &pl) 
  {
    eVec3 pl1_pl2 = pl[0] - pl[1];
    eVec3 pl1_pl3 = pl[0] - pl[2];
    return pl1_pl2.cross(pl1_pl3);
  }

  // Given a point p not on a plane pl, generate the projection of p onto pl
  inline eVec3 proj_pl(const std::vector<eVec3> &pl,const eVec3 &p) 
  {
    eVec3 u = p - pl[0];
    eVec3 n = norm_pl(pl);
    double proj_u_n = u.dot(n);
    double norm_n = n.dot(n);
    return (u - ((proj_u_n / norm_n) * n));
  }

  inline eVec3 proj_pl(const std::vector<eVec3> &pl, const eVec3 &p, const eVec3 &n) 
  {
    eVec3 u = p - pl[0];
    double proj_u_n = u.dot(n);
    double norm_n = n.dot(n);
    return (u - ((proj_u_n / norm_n) * n));
  }

  inline double triple_product(const std::vector<eVec3> &pl,const eVec3 &p) 
  {
    eVec3 pl1_pl2 = pl[0] - pl[1];
    eVec3 pl1_pl3 = pl[0] - pl[2];
    return p.dot(pl1_pl2.cross(pl1_pl3));
  }

  // Rewrite this for Eigen
  inline double distanceToSegment(const eVec3 &point, const eVec3 &A,const eVec3 &B,eVec3 closestPoint) 
  {

    // Vector from A to B
    eVec3 AB = B - A;
    // Vector from A to the point
    eVec3 AP = point - A;
    // Compute the length squared of the segment
    double AB_length_squared = AB.dot(AB);
    // Handle the degenerate case where the segment is a point
    if (AB_length_squared < 1e-6) 
      {
        closestPoint = A;
        return std::sqrt(AP.dot(AP));
      }

    // Project the point onto the segment and find the projection ratio
    double projectionRatio = AP.dot(AB) / AB_length_squared;
    //(AP[0] * AB[0] + AP[1] * AB[1] + AP[2] * AB[2]) / AB_length_squared;

    // Clamp the projection ratio to [0, 1] to get the closest point on the
    // segment
    projectionRatio = std::max(0.0, std::min(1.0, projectionRatio));

    // Compute the closest point on the segment
    closestPoint = A + projectionRatio * AB;
    // Compute the distance from the point to the closest point on the segment
    eVec3 diff = point - closestPoint;
    return std::sqrt(diff.dot(diff));
  }

  // Calculate the barycentric coodinates of a point in relation to a triangle on
  // a plane
  inline void getBarycentricCoordinates(const eVec3 &point, const eVec3 &A,const eVec3 &B,
                                 const eVec3 &C, double u, double v,double w) 
  {
    eVec3 v0 = point - A, v1 = point - B, v2 = point - C;

    double d00 = v0.dot(v0), d01 = v1.dot(v0), d11 = v1.dot(v1), d20 = v2.dot(v0), d21 = v2.dot(v1);
    double denom = d00 * d11 - d01 * d01;
    v = (d11 * d20 - d01 * d21) / denom;
    w = (d00 * d21 - d01 * d20) / denom;
    u = 1.0 - v - w;
    return;
  }

  inline bool isPointInsideTriangle(const eVec3 &point,const eVec3 &A, const eVec3 &B,
                             const eVec3 &C) 
  {
    double u, v, w;
    getBarycentricCoordinates(point, A, B, C, u, v, w);
    return (u >= 0.0 && v >= 0.0 && w >= 0.0);
  }
  ////////////////////////////////////////////////////////////////////////////////
  ///
  /// Mathematical tools for calculating haptic interaction
  ///
  ////////////////////////////////////////////////////////////////////////////////

  // Returns the square of the distance between two 3D points
  inline double distance_square3(const eVec3 &u, const eVec3 &v) {return u.dot(v);}

  // Reutrns the distance between two 3D points
  inline double distance3(const eVec3 &u, const eVec3 &v) {return std::sqrt(distance_square3(u, v));}

  // Projects a point in 3D space onto a line defined by an initial point and an
  // end point
  inline eVec3 Proj_Line3D(const eVec3 &init_point,const eVec3 &end_point,const eVec3 &ppoint) 
  {
    eVec3 e1 = end_point - init_point;
    eVec3 e2 = ppoint - init_point;
    double proj_ratio = e1.dot(e2);
    double e1_lengthsq = e1.dot(e1);

    eVec3 proj_point = init_point + (proj_ratio * e1 / e1_lengthsq);
    return proj_point;
  }

  // Determines whether a point's projection is on a line segment defined by an
  // initial point and an end point
  inline bool Proj_Point_on_Line_Segment3d(const eVec3 &init_point,const eVec3 &end_point,const eVec3 &ppoint) 
  {
    eVec3 e1 = end_point - init_point;
    double e1_normsq = e1.dot(e1);

    eVec3 e2 = ppoint - end_point;
    double dot_prod = e1.dot(e2);

    return (dot_prod >= 0 && dot_prod <= e1_normsq);
  }

  // Determines if the projection of a point is within a disk's radius
  inline bool Point_on_Disk(const eVec3 &point, const double radius,
                     const double height, int axis) 
  {

    eVec3 proj_point, center;
    if (axis % 3 == 0) 
      {
        center = (eVec3){0.0, 0.0, height};
        proj_point = (eVec3){point[0], point[1], height};
      }

    else if (axis % 3 == 1) 
      {
        center = (eVec3){0.0, height, 0.0};
        proj_point = (eVec3){point[0], height, point[2]};
      }

    else 
      {
        center = (eVec3){height, 0.0, 0.0};
        proj_point = (eVec3){height, point[1], point[2]};
      }

    eVec3 ray = proj_point - center;

    return (ray.norm() <= radius);
  }

  // -- Build a frame whose +Z = n (keeps your patch aligned)
  inline cMat3 makeFrameFromNormal(const cVec3& n_hat)
  {
    using namespace chai3d;
    cVec3 n = n_hat;
    if (n.lengthsq() < 1e-12) n.set(0,0,1);
    n.normalize();
    cVec3 up = (std::fabs(n.z()) > 0.9) ? cVec3(1,0,0) : cVec3(0,0,1);
    cVec3 t1 = cCross(up, n); t1.normalize();
    cVec3 t2 = cCross(n, t1); t2.normalize();
    cMat3 R; R.setCol0(t1); R.setCol1(t2); R.setCol2(n);
    return R;
  }

  inline bool barycentricUVW( const cVec3& P, const cVec3& A, const cVec3& B,const cVec3& C,
                              double& u, double& v, double& w)
  {
    const double eps = 1e-12;

    // Project P onto the plane of triangle ABC
    cVec3 e0 = B - A, e1 = C - A, N  = cNormalize(cCross(e0, e1));
    double     d = cDot(P - A, N);
    cVec3  Q = P - d * N; // projected point on the triangle's plane

    // Compute barycentric coordinates of Q
    double d00 = cDot(e0, e0), d01 = cDot(e0, e1), d11 = cDot(e1, e1);
    cVec3 v2 = Q - A;
    double d20 = cDot(v2, e0), d21 = cDot(v2, e1);

    double denom = d00 * d11 - d01 * d01;
    if (std::fabs(denom) < eps) return false; // degenerate triangle

    v = (d11 * d20 - d01 * d21) / denom;
    w = (d00 * d21 - d01 * d20) / denom;
    u = 1.0 - v - w;

    return true;
  }

}// namespace sbrm

/*Tolerances*/

/*Time Utils*/

/*Vector Adapters*/
namespace sbrm
{

  //Conversions to CGAL_Point3
  inline CGAL_Point3 CHAItoCPoint(const cVec3& p) {return CGAL_Kernel::Point_3(p.x(),p.y(),p.z());}

  inline CGAL_Point3 EigentoCPoint(const eVec3& p) {return CGAL_Kernel::Point_3(p.x(),p.y(),p.z());}

  //Conversions to CGAL_Vector3
  inline CGAL_Vector3 CHAItoCVec(const cVec3& v){return CGAL_Kernel::Vector_3(v.x(),v.y(),v.z());}

  inline CGAL_Vector3 EigentoCVec(const eVec3& v){return CGAL_Kernel::Vector_3(v.x(),v.y(),v.z());}
  //Conversions to eVec3
  inline eVec3 CGAL_PtoEigen(const CGAL_Point3& p) {return Eigen::Vector3d(p.x(),p.y(),p.z());}

  inline eVec3 CGAL_VtoEigen(const CGAL_Vector3& v) {return Eigen::Vector3d(v.x(),v.y(),v.z());}

	inline eVec3 CHAItoEigen(const cVec3& v){return Eigen::Vector3d(v.x(), v.y(), v.z());}

  //Conversions to cVec3
  inline cVec3 CGAL_PtoCHAI(const CGAL_Point3& p) {return chai3d::cVector3d(p.x(),p.y(),p.z());}

  inline cVec3 CGAL_VtoCHAI(const CGAL_Vector3& v) {return chai3d::cVector3d(v.x(),v.y(),v.z());}
  
	inline cVec3 EigentoCHAI(const eVec3& v) {return chai3d::cVector3d(v.x(), v.y(), v.z());}



  // Add CGAL Point3 <-> Eigen/CHAI conversions if you like

} // namespace sbrm

#endif
