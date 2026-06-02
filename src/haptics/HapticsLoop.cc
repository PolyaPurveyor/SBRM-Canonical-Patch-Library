#include "sbrm/haptics/HapticsLoop.h"

namespace sbrm
{
  HapticsLoop::HapticsLoop(DeviceContext& devCtx,
                           chai3d::cGenericObject* obj,
                           IForceModel& forceModel,
                           std::function<void(const cContactState&)> preForceUpdate)
  {
    m_ctx = &devCtx;
    m_obj = obj;
    m_forceModel = &forceModel;
    m_preForceUpdate = preForceUpdate;

    if(m_obj)
      initCanonicalPatch();

    m_forceOut.force.set(0,0,0);
    m_forceOut.torque.set(0,0,0);
    m_forceOut.gripForce = 0.0;

    if (auto* mm = dynamic_cast<chai3d::cMultiMesh*>(m_obj))
      m_contact.init(*m_ctx, mm);
    else
      m_contact.reset();
  }

  HapticsLoop::~HapticsLoop() {clearCanonicalPatch();}

  void HapticsLoop::setTPCC(double tpcc)
  {
    if (tpcc < 0.0)
      tpcc = 0.0;

    if (tpcc > 1.0)
      tpcc = 1.0;

    m_tpcc = tpcc;
  }


  double HapticsLoop::tpcc() const {return m_tpcc;}

  void HapticsLoop::setForcesEnabled(bool enabled)
  { 
    m_forcesEnabled = enabled;
  }

  void HapticsLoop::updateOnce()
  {
    if (!m_ctx || !m_forceModel)
      return;

    stepReadDevice();

    bool btn = false;
    m_ctx->dev->getUserSwitch(0, btn);
    m_ctx->buttonEngaged = btn;

    stepBuildContact();
    stepUpdateForceGeometry();
    stepComputeForce();
    stepSendForce();
  }
  
  void HapticsLoop::stepReadDevice()
  {
    m_ctx->updateFromDevice();
  }

  void HapticsLoop::stepBuildContact()
  {
    if (m_contact.cgInfo)
      {
        m_contact.buildContactState(*m_ctx);
        return;
      }

    m_contact.inContact = false;
  }

  void HapticsLoop::stepUpdateForceGeometry()
  {
    updateCanonicalPatch();
    applyPatchVisibility();

    if (m_preForceUpdate)
      m_preForceUpdate(m_contact);
  }
  
  void HapticsLoop::stepComputeForce()
  {
    m_forceOut = m_forceModel->compute(*m_ctx, m_contact);

    auto meshProxy = dynamic_cast<MeshProxyWallModel*>(m_forceModel);
    if (meshProxy)
      m_ctx->proxy_position = meshProxy->lastProxyPos();
    else
      m_ctx->proxy_position = m_ctx->tool_position;

    if (!m_forcesEnabled)
      {
        m_forceOut.force.set(0,0,0);
        m_forceOut.torque.set(0,0,0);
        m_forceOut.gripForce = 0.0;
      }
  }

  void HapticsLoop::initCanonicalPatch()
  {
    if (!m_ctx || !m_ctx->device_world || m_patchMesh)
      return;

    m_patchMesh = new chai3d::cMesh();
    m_ctx->device_world->addChild(m_patchMesh);

    chai3d::cCreatePlane(m_patchMesh, m_patchSize, m_patchSize);

    m_patchMesh->setShowEnabled(false);
    m_patchMesh->setHapticEnabled(true);
    m_patchMesh->setUseCulling(false);
    m_patchMesh->m_material->setStiffness(m_patchStiffness);
    m_patchMesh->m_material->setStaticFriction(m_patchStaticFriction);
    m_patchMesh->m_material->setDynamicFriction(m_patchDynamicFriction);
    m_patchMesh->m_material->setHapticTriangleSides(true, true);
    m_patchMesh->createAABBCollisionDetector(m_ctx->toolRadius);
  }

  void HapticsLoop::clearCanonicalPatch()
  {
    if (!m_patchMesh)
      return;

    if (m_ctx && m_ctx->device_world)
      m_ctx->device_world->removeChild(m_patchMesh);

    delete m_patchMesh;
    m_patchMesh = nullptr;
    m_patchState.reset();
  }

  void HapticsLoop::updateCanonicalPatch()
  {
    if (!m_patchMesh)
      return;

    if (m_contact.can_patch.valid)
      m_patchState.updateFromTargetTPCC(m_contact.can_patch, m_tpcc);

    if (m_patchState.valid)
      {
        m_patchMesh->setLocalPos(m_patchState.center);
        m_patchMesh->setLocalRot(m_patchState.rotation());
      }
  }

  void HapticsLoop::applyPatchVisibility()
  {
    if (!m_patchMesh)
      return;

    m_patchMesh->setShowEnabled(usingPatch());
  }



  void HapticsLoop::stepSendForce()
  {
    m_ctx->applyForce(m_forceOut.force);
    m_lastForce = m_forceOut.force;
  }
} // namespace sbrm 
