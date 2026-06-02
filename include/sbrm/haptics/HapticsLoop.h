#ifndef HAPTICS_LOOP_H
#define HAPTICS_LOOP_H

#include "sbrm/core/SBRM_Core.h"
#include "sbrm/device/DeviceManager.h"
#include "sbrm/haptics/ContactModel.h"
#include "sbrm/force_models/IForceModel.h"
#include "sbrm/force_models/MeshProxyWallModel.h"

#include <functional>

namespace sbrm
{
  class HapticsLoop
  {
  public:
    HapticsLoop(DeviceContext& devCtx,
                chai3d::cGenericObject* obj,
                IForceModel& forceModel,
                std::function<void(const cContactState&)> preForceUpdate = nullptr);

    ~HapticsLoop();

    void setForcesEnabled(bool enabled);
    void updateOnce();
    inline const DeviceContext& ctx() const { return *m_ctx; }
    inline const cContactState& contact() const { return m_contact; }
    inline const chai3d::cVector3d& lastForce() const { return m_lastForce; }
    inline chai3d::cGenericObject* activeObject() const
    {
      if (usingPatch())
        return m_patchMesh;

      return m_obj;
    }

    inline const TangentPlane& activePatch() const { return m_patchState; }

    inline bool usingPatch() const
    {
      return m_ctx && m_ctx->buttonEngaged && m_patchMesh && m_patchState.valid;
    }

    void setTPCC(double tpcc);
    double tpcc() const;

  private:
    void stepReadDevice();
    void stepBuildContact();
    void stepUpdateForceGeometry();
    void stepComputeForce();
    void stepSendForce();

    void initCanonicalPatch();
    void clearCanonicalPatch();
    void updateCanonicalPatch();
    void applyPatchVisibility();

  private:
    DeviceContext* m_ctx = nullptr;
    chai3d::cGenericObject* m_obj = nullptr;
    IForceModel* m_forceModel = nullptr;
    std::function<void(const cContactState&)> m_preForceUpdate;
    chai3d::cMesh* m_patchMesh = nullptr;
    TangentPlane m_patchState;
    double m_tpcc = 0.025;
    double m_patchSize = 0.03;
    double m_patchStiffness = 900.0;
    double m_patchStaticFriction = 0.25;
    double m_patchDynamicFriction = 0.15;
    cContactState m_contact;
    ForceOutput m_forceOut;
    bool m_forcesEnabled = true;
    chai3d::cVector3d m_lastForce = chai3d::cVector3d(0,0,0);
  };
} // namespace sbrm

#endif
