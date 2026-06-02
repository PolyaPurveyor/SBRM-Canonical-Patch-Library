#include "sbrm/force_models/MeshProxyWallModel.h"
#include "sbrm/haptics/HapticsLoop.h"

namespace sbrm
{
  MeshProxyWallModel::MeshProxyWallModel(double collisionRadius,
                                         double epsilonBase,
                                         bool clampForceToDevice)
    : m_collisionRadius(collisionRadius),
      m_epsilonBase(epsilonBase),
      m_clampForceToDevice(clampForceToDevice)
  {}

  void MeshProxyWallModel::notifyMeshChanged()
  {
    m_collisionReady = false;
    m_proxyInitialized = false;
  }

  void MeshProxyWallModel::setCollisionRadius(double r)
  {
    m_collisionRadius = r;
    m_collisionReady = false;
    m_proxyInitialized = false;
  }

  void MeshProxyWallModel::setEpsilonBase(double eps)
  {
    m_epsilonBase = eps;
    m_proxyInitialized = false;
  }

  void MeshProxyWallModel::enableDeviceClamp(bool enable)
  {
    m_clampForceToDevice = enable;
  }

  void MeshProxyWallModel::setForceObject(chai3d::cGenericObject* obj)
  {
    m_forceObject = obj;
    m_collisionReady = false;
    m_proxyInitialized = false;
  }

  bool MeshProxyWallModel::validateInputs(const DeviceContext& devCtx,
                                          const cContactState& contact) const
  {
    if (!devCtx.device_world)
      return false;

    if (!m_forceObject)
      return false;

    return true;
  }

  bool MeshProxyWallModel::shouldComputeProxyForce(const cContactState& contact) const  {return true;}

  bool MeshProxyWallModel::ensureCollisionDetectors(const DeviceContext& devCtx,
                                                    const cContactState& contact)
  {
    using namespace chai3d;

    if (!m_forceObject)
      return false;

    double colR = (m_collisionRadius > 0.0) ? m_collisionRadius : devCtx.toolRadius;
    if (colR <= 0.0)
      colR = 0.005;

    bool ok = true;

    if (auto mm = dynamic_cast<cMultiMesh*>(m_forceObject))
      {
        for (unsigned int i = 0; i < mm->getNumMeshes(); ++i)
          {
            cMesh* sub = mm->getMesh(i);
            if (!sub)
              {
                ok = false;
                continue;
              }

            if (!sub->getCollisionDetector())
              sub->createAABBCollisionDetector(colR);
          }
      }
    else if (auto mesh = dynamic_cast<cMesh*>(m_forceObject))
      {
        if (!mesh->getCollisionDetector())
          mesh->createAABBCollisionDetector(colR);
      }
    else
      {
        ok = false;
      }

    devCtx.device_world->computeGlobalPositions(true);
    return ok;
  }

  void MeshProxyWallModel::initializeProxy(const DeviceContext& devCtx)
  {
    chai3d::cVector3d x0 = devCtx.tool_position;

    m_proxy.initialize(devCtx.device_world, x0);
    m_proxy.setProxyRadius(devCtx.toolRadius);

    if (m_epsilonBase > 0.0)
      m_proxy.setEpsilonBaseValue(m_epsilonBase);

    m_proxyInitialized = true;
  }

  void MeshProxyWallModel::clampToDeviceLimits(const DeviceContext& devCtx,
                                               chai3d::cVector3d& F) const
  {
    if (!m_clampForceToDevice)
      return;

    double maxF = devCtx.maxLinearForce;
    if (maxF <= 0.0)
      return;

    double n = F.length();
    if (n > maxF)
      F.mul(maxF / n);
  }


  void MeshProxyWallModel::setHapticsLoop(HapticsLoop* loop)
  {
    m_hapticsLoop = loop;
    m_collisionReady = false;
    m_proxyInitialized = false;
  }

  ForceOutput MeshProxyWallModel::compute(const DeviceContext& devCtx,
                                          const cContactState& contact)
  {
    ForceOutput out;
    out.force.zero();
    out.torque.zero();
    out.gripForce = 0.0;

    if (m_hapticsLoop)
      {
        chai3d::cGenericObject* obj = m_hapticsLoop->activeObject();

        if (obj != m_forceObject)
          {
            m_forceObject = obj;
            m_collisionReady = false;
            m_proxyInitialized = false;
          }
      }
    
    if (!validateInputs(devCtx, contact))
      return out;

    if (!shouldComputeProxyForce(contact))
      return out;

    if (!m_collisionReady)
      m_collisionReady = ensureCollisionDetectors(devCtx, contact);

    if (!m_collisionReady)
      return out;

    if (!m_proxyInitialized)
      initializeProxy(devCtx);

    chai3d::cVector3d x_dev = devCtx.tool_position;
    chai3d::cVector3d v_dev = devCtx.tool_velocity;

    chai3d::cVector3d F = m_proxy.computeForces(x_dev, v_dev);

    clampToDeviceLimits(devCtx, F);

    m_lastForce = F;
    m_lastProxyPos = m_proxy.getProxyGlobalPosition();
    m_lastNumCollisions = m_proxy.getNumCollisionEvents();

    out.force = F;
    return out;
  }

} // namespace sbrm
