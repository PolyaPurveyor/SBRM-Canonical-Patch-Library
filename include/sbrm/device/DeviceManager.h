#ifndef DEV_MAN_H
#define DEV_MAN_H
#include "sbrm/core/SBRM_Core.h"
#include <chrono>
#include <cmath>
#include <ctime>
#include <iomanip>
#include <string>
#include <sstream>

#ifdef HAS_DHD
extern "C"
#  include <dhdc.h>
#endif

namespace sbrm
{
  struct DeviceContext
  {
    chai3d::cWorld* device_world;

    //Core handle
    chai3d::cGenericHapticDevicePtr dev;
    chai3d::cHapticDeviceInfo info;
    chai3d::cToolCursor* device_tool;

    //Vector Quantities
    cVec3 tool_position;
    cVec3 tool_velocity;
    cMat3 tool_orientation;
    cVec3 proxy_position;

    //Timestep/sample period
    double sample_time;           // sample period [s]
    double delta_time;
    //Scaling
    double workspaceScaleFactor; //tool->getWorkspaceScaleFactor()
    double toolRadius;           //meters

    //Limits (already scaled to virtual space)
    double maxLinearForce;       // N
    double maxStiffness;         // N/m
    double maxDamping;           // Ns/m
    double cutoff_freq = 30;
    double freq_alpha;
    //Capacities/options

    bool supportsForce;
    bool supportsGripperForce;
    bool useGripperUserSwitch;
    bool useGripperAsButton0;
    bool forceEnabled;
    bool buttonEngaged;
    //Sigma x.7 device Limits
    inline static constexpr double MaxTransForce   = 20.0; //Max Transitional Force (N)
    inline static constexpr double MaxWristTorque = 0.4;  //Max Wrist Torque (Nm)
    inline static constexpr double MaxGraspForce   = 8.0;  //Max Grasp Force (N)



    void setSamplePeriod(double sample_time_seconds)
    {
      if (sample_time_seconds <= 0.00025)
        sample_time_seconds = 0.00025;

      sample_time = sample_time_seconds;
    }


    inline bool initDeviceContext(chai3d::cWorld* world, chai3d::cToolCursor* tool, double sample_time_seconds = 0.00025, double toolrad = 0.005, double forceClampN  = 7.0)
    {
      using namespace chai3d;

      if (!world)
        return false;

      device_world = world;
      if (!tool)
        return false;

      // Get underlying device
      device_tool = tool;
      cGenericHapticDevicePtr device = tool->getHapticDevice();
      if (!device)
        return false;

      dev  = device;
      info = device->getSpecifications();

      // Workspace scale from the tool (virtual/physical mapping)
      workspaceScaleFactor = device_tool->getWorkspaceScaleFactor();

      // Tool radius (for collisions, visuals, etc.)
      if(toolrad <= 0.005)
        toolrad = 0.005;
      toolRadius = toolrad;

      if (forceClampN >= 8.0)
        forceClampN = 8.0;
      device_tool->setRadius(toolRadius);

      // Capability limits (scaled to virtual workspace)
      maxLinearForce = std::min(info.m_maxLinearForce, forceClampN);
      maxStiffness   = info.m_maxLinearStiffness/workspaceScaleFactor;
      maxDamping     = info.m_maxLinearDamping/workspaceScaleFactor;

      // Basic capability flags
      supportsForce        = (info.m_maxLinearForce > 0.0);
      supportsGripperForce = false;  // you never explicitly checked this before
      useGripperUserSwitch = true;
      useGripperAsButton0  = true;
      forceEnabled         = true;
      buttonEngaged        = false;
      // Try to enable forces via CHAI3D API
      device->setEnableGripperUserSwitch(true);

      // Optional: Force Dimension / DHD-specific bits
      // Only compiled if you link against the DHD SDK and define something like HAS_DHD.
#ifdef HAS_DHD
      // Enable main force
      if (dhdEnableForce(DHD_ON) == 0)
        forceEnabled = true;


      // Try to emulate button with gripper (if present)
      if (dhdEmulateButton(DHD_ON, 0) == 0)
        {
          useGripperUserSwitch = true;
          useGripperAsButton0  = true;
        }

      // Try to enable gripper force (ignore failure)
      if (dhdEnableGripperForce(DHD_ON, 0) == 0)
        supportsGripperForce = true;
#else
      // Non-DHD path: assume CHAI3D forces are enabled elsewhere
      forceEnabled = supportsForce;
#endif

      device_tool->updateFromDevice();

      tool_position = device_tool->getDeviceGlobalPos();
      tool_velocity = cVec3(0,0,0);
      tool_orientation = device_tool->getDeviceGlobalRot();
      proxy_position = tool_position;
      setSamplePeriod(sample_time_seconds);

      double tau = 1.0/(2.0*M_PI*cutoff_freq);
      freq_alpha = sample_time/(tau+sample_time);

      return true;
    }

    inline void updateFromDevice()
    {
 
      device_tool->updateFromDevice();

      // RAW device pose (meters, sane)
      // chai3d::cVector3d p_raw;
      //dev->getPosition(p_raw);

      // Optional: raw orientation (if you need it)
      //chai3d::cMatrix3d R_raw;
      //dev->getRotation(R_raw);

      // Update library state from RAW pose
      cVec3 prev_tool_position = tool_position;
      cVec3 prev_tool_velocity = tool_velocity;

      tool_position = device_tool->getDeviceGlobalPos();
      tool_orientation = device_tool->getDeviceGlobalRot();

      cVec3 velocity_raw = (tool_position - prev_tool_position)/sample_time;
      tool_velocity = (freq_alpha*velocity_raw) + ((1-freq_alpha)*prev_tool_velocity);
    }

    inline void applyForce(const cVec3& F_in)
    {
      cVec3 F = F_in;
      if( !(std::isfinite(F.x()) && std::isfinite(F.y()) && std::isfinite(F.z())) )
        F.zero();

      double maxF = maxLinearForce;
      double Fnorm = F.length();
      if (Fnorm > maxF)
        F.mul(maxF/Fnorm);

      dev->setForce(F);
    }

  };

  //Determines whether the current device is a Sigma 7 device or not
	inline static chai3d::cGenericHapticDevicePtr pickSigmaOrDefault(chai3d::cHapticDeviceHandler& handler)
	{
    using namespace chai3d;
	  cGenericHapticDevicePtr best;
	  const int n = handler.getNumDevices();
	  for (int i = 0; i < n; ++i)
	    {
	      cGenericHapticDevicePtr device;
	      handler.getDevice(device, i);
	      if (!device)
          continue;
	      auto info = device->getSpecifications();
	      std::string& man = info.m_manufacturerName,
          mdl = info.m_modelName;
	      if (man.find("Force Dimension") != std::string::npos ||
            mdl.find("sigma") != std::string::npos ||
            mdl.find("Sigma") != std::string::npos)
          return device;
	      if (!best)
          best = device;
	    }
	  return best;
	}


  //Determines whether to use a cToolCursor or cToolGripper object in simulation
	inline int getToolTargets(chai3d::cGenericTool* toolBase, chai3d::cVector3d outQ[2])
	{
	  int n = toolBase ? toolBase->getNumHapticPoints() : 0;
	  if (n <= 0)
	    return 0;

	  if (n >= 1)
	    {
	      chai3d::cHapticPoint* hp0 = toolBase->getHapticPoint(0);
	      outQ[0] = hp0 ? hp0->getGlobalPosGoal() : toolBase->getGlobalPos();
	    }
	  if (n >= 2)
	    {
	      chai3d::cHapticPoint* hp1 = toolBase->getHapticPoint(1);
	      outQ[1] = hp1 ? hp1->getGlobalPosGoal() : toolBase->getGlobalPos();
	      return 2;
	    }
	  return 1;
	}


} //end sbrm



//Creates a filename string based off of the current time
inline std::string ymd_hms_now()
{
  using clock = std::chrono::system_clock;
  auto now = clock::now();
  std::time_t tt = clock::to_time_t(now);

  std::tm tm{};
#if defined(_WIN32)
	gmtime_s(&tm, &tt);
#else
	gmtime_r(&tt, &tm);
#endif

  std::ostringstream oss;
  oss << std::put_time(&tm, "%Y-%m-%d-%H-%M-%S");
  return oss.str();
}

#endif
