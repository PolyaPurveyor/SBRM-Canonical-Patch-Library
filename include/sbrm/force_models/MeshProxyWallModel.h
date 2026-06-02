#ifndef MESHPROXYWALLMODEL_H
#define MESHPROXYWALLMODEL_H

#include "sbrm/core/SBRM_Core.h"
#include "sbrm/device/DeviceManager.h"
#include "sbrm/haptics/ContactModel.h"
#include "sbrm/force_models/IForceModel.h"


namespace sbrm
{
  class HapticsLoop;

  class MeshProxyWallModel : public IForceModel
  {
  public:
    MeshProxyWallModel(double collisionRadius = -1.0,
                       double epsilonBase = -1.0,
                       bool clampForceToDevice = true);

    void notifyMeshChanged();

    void setCollisionRadius(double r);
    void setEpsilonBase(double eps);
    void enableDeviceClamp(bool enable);

    // NEW: bind the CHAI object used for proxy collision/force
    void setForceObject(chai3d::cGenericObject* obj);
    void setHapticsLoop(HapticsLoop* loop);
    const cVec3& lastProxyPos() const { return m_lastProxyPos; }
    const cVec3& lastForce() const { return m_lastForce; }

    virtual ForceOutput compute(const DeviceContext& devCtx,
                                const cContactState& contact) override;

  protected:
    chai3d::cAlgorithmFingerProxy m_proxy;

    bool m_collisionReady = false;
    bool m_proxyInitialized = false;

    double m_collisionRadius;
    double m_epsilonBase;
    bool   m_clampForceToDevice;

    chai3d::cGenericObject* m_forceObject = nullptr;   // NEW
    HapticsLoop* m_hapticsLoop = nullptr;
    chai3d::cVector3d m_lastProxyPos = chai3d::cVector3d(0,0,0);
    chai3d::cVector3d m_lastForce    = chai3d::cVector3d(0,0,0);
    int m_lastNumCollisions = 0;

    bool validateInputs(const DeviceContext& devCtx,
                        const cContactState& contact) const;

    bool ensureCollisionDetectors(const DeviceContext& devCtx,
                                  const cContactState& contact);

    void initializeProxy(const DeviceContext& devCtx);

    void clampToDeviceLimits(const DeviceContext& devCtx,
                             chai3d::cVector3d& F) const;

    bool shouldComputeProxyForce(const cContactState& contact) const;

  };
  
} // namespace sbrm

#endif
