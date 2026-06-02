#ifndef PROJ_PATH_H
#define PROJ_PATH_H
#include "sbrm/core/SBRM_Core.h"
#include <deque>

namespace sbrm
{
  struct ProjectedPathState
  {
    size_t maxSamples = 1500;
    std::deque<cVec3> samples;  // we manage our own line list
    cVec3 prevP;
    bool havePrev = false;

    //Initialize the state of the projected path
    inline bool initProjectedPath()
    {
      if (!samples.empty())
        return false;

      havePrev = false;
      return true;
    }


    inline void appendProjectedPoint(const cVec3& pProjWorld)
    {
      // Add a segment from previous point
      if (havePrev)
        {
          samples.push_back(pProjWorld);
          // Cap segments: remove oldest line objects
          while (samples.size() > maxSamples)
            samples.pop_front();
        }

      else
        {
          samples.clear();
          samples.push_back(pProjWorld);
          havePrev = true;
        }

      prevP = pProjWorld;
    }

    inline bool clearProjectedPath()
    {
      if (samples.empty())
        return false;

      samples.clear();
      havePrev = false;
      return true;
    }
  };
} //namespace sbrm


#endif
