#ifndef PROJ_PATH_RENDER_H
#define PROJ_PATH_RENDER_H
#include "sbrm/geometry/ProjectedPath.h"
#include <deque>

namespace sbrm
{
  struct ProjectedPathRender
  {
    double lineWidth = 2.0;
    bool   drawDots  = false;
    double dotRadius = 0.0;
    size_t maxSegments, last_count = 0;
    chai3d::cColorf lineColor = chai3d::cColorf(0.1f, 0.8f, 1.0f, 1.0f);
    chai3d::cColorf dotColor  = chai3d::cColorf(1.0f, 0.4f, 0.1f, 1.0f);

    std::vector<chai3d::cShapeLine*>   lines;
    std::vector<chai3d::cShapeSphere*> dots;

    chai3d::cGenericObject* group = nullptr;




    // Create the group and attach to world (render-only responsibility)
    inline void init(chai3d::cWorld* world)
    {
      if (group) return;
      group = new chai3d::cGenericObject();
      world->addChild(group);
    }

    // Rebuild visual path from the state samples
    inline void syncFromState(const ProjectedPathState& state)
    {
      if (!group) return;
      const auto& pts = state.samples;

      // If history reset or shrank a lot, full rebuild once:
      if (pts.size() < 2 || pts.size() < last_count)
        {
          clear();
          last_count = 0;
        }

      // Append new segments/dots only
      if (pts.size() >= 2)
        {
          // dots
          if (drawDots)
            {
              double r = (dotRadius > 0.0) ? dotRadius : lineWidth * 0.0015;
              for (size_t i = last_count; i < pts.size(); ++i)
                {
                  auto* dot = new chai3d::cShapeSphere(r);
                  dot->setLocalPos(pts[i]);
                  dot->m_material->setColorf(dotColor.getR(), dotColor.getG(),
                                             dotColor.getB(), dotColor.getA());
                  group->addChild(dot);
                  dots.push_back(dot);
                }
            }
          
        // lines between consecutive points
        size_t start = (last_count > 0) ? last_count - 1 : 1;
        for (size_t i = start; i < pts.size(); ++i)
          {
            auto* seg = new chai3d::cShapeLine(pts[i-1], pts[i]);
            seg->setLineWidth(lineWidth);
            seg->m_colorPointA = lineColor;
            seg->m_colorPointB = lineColor;
            group->addChild(seg);
            lines.push_back(seg);
          }
      }

      last_count = pts.size();
    }


    // Remove all CHAI3D objects owned by the renderer
   inline void clear()
    {
      if (!group) return;

      for (auto* ln : lines)
        {
          group->removeChild(ln);
          delete ln;
        }
      lines.clear();

      for (auto* d : dots)
        {
          group->removeChild(d);
          delete d;
        }
      dots.clear();
    }
  };

} //namespace sbrm


#endif
