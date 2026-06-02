#ifndef IFORCEMODEL_H
#define IFORCEMODEL_H
#include "sbrm/core/SBRM_Core.h"
#include "sbrm/device/DeviceManager.h"
#include "sbrm/haptics/ContactModel.h"
namespace sbrm
{
  struct ForceOutput
  {
    cVec3 force;
    cVec3 torque;
    double gripForce;
  };

  class IForceModel
  {
  public:
    virtual ~IForceModel() = default;
    virtual ForceOutput compute(const DeviceContext& devCtx,const cContactState& contact) = 0;
  };
}

#endif
