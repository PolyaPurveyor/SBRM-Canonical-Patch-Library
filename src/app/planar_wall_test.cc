//==============================================================================
// Planar Wall Test (SBRM)
//
// Minimal CHAI3D + SBRM app to validate NormalWallModel in MODE_COLGATE
// against a simple infinite plane (no mesh / CGAL).
//
//   - Plane at z = 0 with +z normal.
//   - Tool sphere interacts with plane via SBRM buildContactState().
//   - HapticsLoop: device -> contact -> force model -> device.
//
// Add logging later (penetration, v_n, clamp values, |F|).
//==============================================================================

#include <iostream>
#include <string>
#include <fstream>
#include <chrono>
#include <iomanip>
#include "sbrm/sbrm.h"

//#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

using namespace chai3d;
using namespace sbrm;

//------------------------------------------------------------------------------
// GENERAL SETTINGS
//------------------------------------------------------------------------------

// stereo Mode
/*
  C_STEREO_DISABLED:            Stereo is disabled 
  C_STEREO_ACTIVE:              Active stereo for OpenGL NVDIA QUADRO cards
  C_STEREO_PASSIVE_LEFT_RIGHT:  Passive stereo where L/R images are rendered next to each other
  C_STEREO_PASSIVE_TOP_BOTTOM:  Passive stereo where L/R images are rendered above each other
*/
cStereoMode stereoMode = C_STEREO_DISABLED;

// fullscreen mode
bool fullscreen = false;

// mirrored display
bool mirroredDisplay = false;



//------------------------------------------------------------------------------
// Global app state
//------------------------------------------------------------------------------

GLFWwindow* g_window = nullptr;
int g_width = 0, g_height = 0;
// swap interval for the display context (vertical synchronization)
int g_swapInterval = 1;

cWorld* g_world = nullptr;
cCamera* g_camera = nullptr;
cDirectionalLight* g_light = nullptr;

cHapticDeviceHandler* g_handler = nullptr;
cGenericHapticDevicePtr g_device;
cToolCursor* g_tool = nullptr;
cShapeSphere* g_toolViz = nullptr;
cMultiMesh* g_multimesh = nullptr;

cFontPtr g_font;
cLabel* g_labelRates = nullptr;

bool g_simulationRunning = false;
bool g_simulationFinished = true;

cThread* g_hapticsThread = nullptr;
cFrequencyCounter g_freqCounterHaptics;
cFrequencyCounter g_freqCounterGraphics;

// SBRM objects
DeviceContext g_devCtx;
IForceModel* g_wallModel = nullptr;
HapticsLoop* g_hapticsLoop = nullptr;
TangentPlaneRender g_planeRender;
//cVector3d ee_pos,ee_force; //Manipulandum End-Effector Position and Force
double toolRadius = 0.005;
double F_current = 0.0;
std::ofstream g_log;
bool g_logEnabled = true;
std::chrono::steady_clock::time_point g_t0;
std::chrono::steady_clock::time_point g_tLastPrint;
long long g_logTicks = 0;


//------------------------------------------------------------------------------
// Forward declarations
//------------------------------------------------------------------------------

void errorCallback(int error, const char* description);
void windowSizeCallback(GLFWwindow* window, int width, int height);
void keyCallback(GLFWwindow* window, int key, int scancode, int action, int mods);
bool buildPreviewPatch(const DeviceContext& ctx,const cContactState& cs,TangentPlane& preview);
void updateGraphics();
void updateHaptics();
void close();

//------------------------------------------------------------------------------

int main(int argc, char* argv[])
{
  std::cout << std::endl;
  std::cout << "-----------------------------------" << std::endl;
  std::cout << "CHAI3D" << std::endl;
  std::cout << "Colgate-style Planar Wall" << std::endl;
  std::cout << "Copyright 2003-2016" << std::endl;
  std::cout << "-----------------------------------" << std::endl << std::endl << std::endl;
  std::cout << "Keyboard Options:" << std::endl << std::endl;
  std::cout << "[f] - Enable/Disable full screen mode" << std::endl;
  std::cout << "[m] - Enable/Disable vertical mirroring" << std::endl;
  std::cout << "[q] - Exit application" << std::endl;

  std::cout << "\n-----------------------------------\n";
  std::cout << "SBRM Planar Wall Test\n";
  std::cout << "[q]/[esc] quit\n";
  std::cout << "-----------------------------------\n\n";

  // GLFW init
  if (!glfwInit())
    {
      std::cerr << "GLFW init failed\n";
      return 1;
    }
  glfwSetErrorCallback(errorCallback);

  // Create window
  const GLFWvidmode* mode = glfwGetVideoMode(glfwGetPrimaryMonitor());
  int w = (int)(0.8 * mode->height);
  int h = (int)(0.5 * mode->height);
  int x = (int)(0.5 * (mode->width  - w));
  int y = (int)(0.5 * (mode->height - h));

  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 2);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);
  glfwWindowHint(GLFW_STEREO, GL_FALSE);

  g_window = glfwCreateWindow(w, h, "SBRM Planar Wall Test", nullptr, nullptr);
  if (!g_window)
    {
      std::cerr << "GLFW window creation failed\n";
      glfwTerminate();
      return 1;
    }

  glfwGetWindowSize(g_window, &g_width, &g_height);
  glfwSetWindowPos(g_window, x, y);
  glfwSetKeyCallback(g_window, keyCallback);
  glfwSetWindowSizeCallback(g_window, windowSizeCallback);

  glfwMakeContextCurrent(g_window);
  glfwSwapInterval(1);

#ifdef GLEW_VERSION
  // initialize GLEW library
  if (glewInit() != GLEW_OK)
    {
      std::cout << "failed to initialize GLEW library" << std::endl;
      glfwTerminate();
      return 1;
    }
#endif

  //----------------------------------------------------------------------
  // World / camera
  //----------------------------------------------------------------------

  g_world = new cWorld();
  g_world->m_backgroundColor.setBlack();

  g_camera = new cCamera(g_world);
  g_world->addChild(g_camera);

  g_camera->set(cVector3d(0.2, 0.2, 0.2),   // camera pos
                cVector3d(0.0, 0.0, 0.0),   // look-at
                cVector3d(0.0, 0.0, 1.0));  // up

  g_camera->setClippingPlanes(0.01, 10.0);
  g_camera->setUseMultipassTransparency(false);;

  // create a directional light source
  g_light = new cDirectionalLight(g_world);

  // insert light source inside world
  g_world->addChild(g_light);

  // enable light source
  g_light->setEnabled(true);

  // define direction of light beam
  g_light->setDir(-1.0, -1.0, -1.0);
  //--------------------------------------------------------------------------
  // HAPTIC DEVICE
  //--------------------------------------------------------------------------
  
  // create a haptic device handler
  g_handler = new cHapticDeviceHandler();

  // get a handle to the first haptic device
  g_handler->getDevice(g_device, 0);
  if (!g_device) { std::cerr << "g_device is null\n"; std::exit(1); }
  // open a connection to haptic device
  g_device->open();

  // calibrate device (if necessary)
  g_device->calibrate();

  // retrieve information about the current haptic device
  cHapticDeviceInfo hapticDeviceInfo = g_device->getSpecifications();


  // if the device has a gripper, enable the gripper to simulate a user switch
  g_device->setEnableGripperUserSwitch(true);

  // create a tool (cursor) and insert into the world
  g_tool = new cToolCursor(g_world);
  g_world->addChild(g_tool);
  g_tool->setShowFrame(false);
  g_tool->setShowContactPoints(false);
  // connect the haptic device to the virtual tool
  g_tool->setHapticDevice(g_device);

  // map the physical workspace of the haptic device to a larger virtual workspace.
  g_tool->setWorkspaceRadius(0.15);
  // define a radius for the virtual tool (sphere)
  g_tool->setRadius(toolRadius);

  // haptic forces are enabled only if small forces are first sent to the device;
  // this mode avoids the force spike that occurs when the application starts when 
  // the tool is located inside an object for instance. 
  g_tool->setWaitForSmallForce(false);

  // start the haptic tool

  g_tool->start();

  g_toolViz = new cShapeSphere(toolRadius);
  g_world->addChild(g_toolViz);
  g_toolViz->m_material->setRedCrimson();
  // g_toolViz->setShowEnabled(true);
  g_toolViz->setLocalPos(g_tool->getGlobalPos());


  double workspaceScaleFactor = g_tool->getWorkspaceScaleFactor();

  // get properties of haptic device
  double maxStiffness	= hapticDeviceInfo.m_maxLinearStiffness / workspaceScaleFactor;
  double maxLinearForce = cMin(hapticDeviceInfo.m_maxLinearForce, 7.0);

  g_planeRender.init(g_world);
  //g_planeRender.visible = true;
  //g_planeRender.setVisible();
  //----------------------------------------------------------------------
  // Plane object (z=0, normal +z)
  //----------------------------------------------------------------------

  //----------------------------------------------------------------------
  // Plane object (z=0, normal +z)
  //----------------------------------------------------------------------

  g_multimesh = new chai3d::cMultiMesh();
  g_world->addChild(g_multimesh);
  g_multimesh->loadFromFile("/home/kalu/Documents/Engineering/Meshes/YCB/16k/OBJ/065-a_cups.obj");
  // Collision detector (build ONCE)

  g_multimesh->computeAllNormals();
  g_multimesh->createAABBCollisionDetector(toolRadius);
  g_multimesh->setHapticEnabled(true, true);
  if (g_multimesh->getMesh(0))
    g_multimesh->getMesh(0)->setHapticEnabled(true);
  // Disable culling (don’t even propagate; keep it simple)
  g_multimesh->setUseCulling(true, true);

  // Visuals

  g_multimesh->getMesh(0)->setUseCulling(true);
  g_multimesh->getMesh(0)->m_material->setBlueCornflower();
  g_multimesh->getMesh(0)->setShowEdges(true);
  g_multimesh->getMesh(0)->setShowTriangles(true);

  g_tool->updateFromDevice();
  chai3d::cVector3d p0 = g_tool->getGlobalPos();

  // Put plane under tool at startup

  g_world->computeGlobalPositions(true);
  // ObjectMeta export (one-line CSV)
  sbrm::ObjectMeta meta;
  //meta.autoPopulate(g_multimesh);               // IMPORTANT: pass the MultiMesh, not g_plane
  //meta.writeCSV("planar_wall_meta.csv");
  //std::string g_filename = "planar_wall_log.csv";


  
  //----------------------------------------------------------------------
  // Mesh Proxy Wall Force Model
  //----------------------------------------------------------------------

  g_wallModel = new MeshProxyWallModel(toolRadius,1e-5,false);
  
  //--------------------------------------------------------------------------
  // WIDGETS
  //--------------------------------------------------------------------------

  // create a font
  g_font = NEW_CFONTCALIBRI20();
    
  // create a label to display the haptic and graphic rate of the simulation
  g_labelRates = new cLabel(g_font);
  g_camera->m_frontLayer->addChild(g_labelRates);
  //----------------------------------------------------------------------
  // SBRM HapticsLoop
  //----------------------------------------------------------------------
  // DeviceContext (SBRM)
  g_world->computeGlobalPositions(true);
  g_tool->updateFromDevice();
  g_devCtx.initDeviceContext(g_world, g_tool, 0.00025, toolRadius, 8.0);

  g_hapticsLoop = new HapticsLoop(g_devCtx, g_multimesh, *g_wallModel);
  dynamic_cast<MeshProxyWallModel*>(g_wallModel)->setHapticsLoop(g_hapticsLoop);
  g_hapticsLoop->setForcesEnabled(true);
  //----------------------------------------------------------------------
  // Start haptics thread
  //----------------------------------------------------------------------

  g_simulationRunning = true;
  g_simulationFinished = false;


  g_t0 = std::chrono::steady_clock::now();
  g_tLastPrint = g_t0;
  //g_log.open("planar_wall_log.csv", std::ios::out | std::ios::trunc);
  /*if (!g_log.is_open())
    std::cerr << "Failed to open planar_wall_log.csv\n";
  else
    {
       g_log << "t,"
            << "v.x,v.y,v.z,"
            << "p_plane.x,p_plane.y,p_plane.z,"
            << "p_proj.x,p_proj.y,p_proj.z,"
            << "n.x,n.y,n.z,"
            << "gap,pen,inC,btn,"
            << "F.x,F.y,F.z\n";
    }*/
  g_hapticsThread = new cThread();
  g_hapticsThread->start(updateHaptics, CTHREAD_PRIORITY_HAPTICS);
  atexit(close);
  //----------------------------------------------------------------------
  // Main graphics loop
  //----------------------------------------------------------------------

  while (!glfwWindowShouldClose(g_window))
    {
      // get width and height of window
      glfwGetWindowSize(g_window, &g_width, &g_height);
      // render graphics
      updateGraphics();

      // swap buffers
      glfwSwapBuffers(g_window);

      // process events
      glfwPollEvents();

      // signal frequency counter
      g_freqCounterGraphics.signal(1);

      
      // Small sleep to be nice to the CPU; graphics isn’t the focus here.
      // cSleepMs(5);
    }

  //----------------------------------------------------------------------
  // Shutdown
  //----------------------------------------------------------------------

  // close window
  glfwDestroyWindow(g_window);

  // terminate GLFW library
  glfwTerminate();
  
  return 0;
} //End Main?

//------------------------------------------------------------------------------
// Callbacks
//------------------------------------------------------------------------------

void errorCallback(int error, const char* description)
{
  std::cerr << "GLFW error " << error << ": " << (description ? description : "") << "\n";
}

void windowSizeCallback(GLFWwindow* window, int width, int height)
{
  // (void)window;
  g_width = width;
  g_height = height;
}

void keyCallback(GLFWwindow* window, int key, int scancode, int action, int mods)
{
  // filter calls that only include a key press
  if ((action != GLFW_PRESS) && (action != GLFW_REPEAT))
    {
      return;
    }

  // option - exit
  else if ((key == GLFW_KEY_ESCAPE) || (key == GLFW_KEY_Q))
    {
      glfwSetWindowShouldClose(window, GLFW_TRUE);
    }

  // option - toggle fullscreen
  else if (key == GLFW_KEY_F)
    {
      // toggle state variable
      fullscreen = !fullscreen;

      // get handle to monitor
      GLFWmonitor* monitor = glfwGetPrimaryMonitor();

      // get information about monitor
      const GLFWvidmode* mode = glfwGetVideoMode(monitor);

      // set fullscreen or window mode
      if (fullscreen)
        {
          glfwSetWindowMonitor(g_window, monitor, 0, 0, mode->width, mode->height, mode->refreshRate);
          glfwSwapInterval(g_swapInterval);
        }
      else
        {
          int w = 0.8 * mode->height;
          int h = 0.5 * mode->height;
          int x = 0.5 * (mode->width - w);
          int y = 0.5 * (mode->height - h);
          glfwSetWindowMonitor(g_window, NULL, x, y, w, h, mode->refreshRate);
          glfwSwapInterval(g_swapInterval);
        }
    }

  // option - toggle vertical mirroring
  else if (key == GLFW_KEY_M)
    {
      mirroredDisplay = !mirroredDisplay;
      g_camera->setMirrorVertical(mirroredDisplay);
    }

  if (action != GLFW_PRESS && action != GLFW_REPEAT)
    return;
    
  if (key == GLFW_KEY_ESCAPE || key == GLFW_KEY_Q)
    glfwSetWindowShouldClose(window, GLFW_TRUE);
}

bool buildPreviewPatch(const DeviceContext& ctx,const cContactState& cs,TangentPlane& preview)
{
  preview.reset();
  preview.eeRadius = ctx.toolRadius;

  // Need valid geometric projection info from the mesh
  if (cs.proj_info.surfaceNormal.lengthsq() < 1e-12)
    return false;

  if (cs.proj_info.projectedPoint.lengthsq() < 1e-12 &&
      (ctx.tool_position - cs.proj_info.projectedPoint).lengthsq() < 1e-12)
    return false;

  // Correct semantics:
  //   eeCenter            = tool position
  //   contact             = projected mesh point + surface normal
  return preview.updateFromContact(ctx.tool_position, cs.proj_info);
}

//------------------------------------------------------------------------------
// Graphics + haptics
//------------------------------------------------------------------------------

void updateGraphics()
{
  const double gHz = g_freqCounterGraphics.getFrequency();
  const double hHz = g_freqCounterHaptics.getFrequency();

  std::string msg = "graphics: " + std::to_string((int)gHz) +
    " Hz | haptics: " + std::to_string((int)hHz) + " Hz";
  g_labelRates->setText(msg);
  g_labelRates->setLocalPos((int)(0.5 * (g_width - g_labelRates->getWidth())), 15);

  const auto& ctx = g_hapticsLoop->ctx();
  const auto& cs  = g_hapticsLoop->contact();

  if (g_toolViz)
    g_toolViz->setLocalPos(ctx.tool_position);

  bool showPreview = false;
  if (g_hapticsLoop ) //&& g_hapticsLoop->usingPatch()
    {
      const TangentPlane& plane = g_hapticsLoop->activePatch();
      showPreview = plane.valid;
      if(showPreview)
        g_planeRender.updateFromTangentPlane(plane);
    }
  g_world->computeGlobalPositions(true);
  g_world->updateShadowMaps(false, mirroredDisplay);
  g_camera->renderView(g_width, g_height);

  glFinish();

  GLenum err = glGetError();
  if (err != GL_NO_ERROR)
    std::cout << "OpenGL error: " << gluErrorString(err) << "\n";
}

void updateHaptics()
{
  // Real-time loop
  g_freqCounterHaptics.reset();

  while (g_simulationRunning)
    {
      g_freqCounterHaptics.signal(1);

      if (g_hapticsLoop)
        g_hapticsLoop->updateOnce();

      if (g_hapticsLoop)
        {
          // Pull state snapshots (no extra computation inside your force model)
          const auto& ctx = g_hapticsLoop->ctx();
          const auto& cs  = g_hapticsLoop->contact();
          const auto& F   = g_hapticsLoop->lastForce();
          //const TangentPlane& plane = cs.can_patch;
          const TangentPlane& plane =  g_hapticsLoop->activePatch();
          auto now = std::chrono::steady_clock::now();
          double t = std::chrono::duration<double>(now - g_t0).count();

          // Tool velocity
          cVector3d v = ctx.tool_velocity;

          // Plane position (TPCP center/origin you’re rendering from ContactState)
          chai3d::cVector3d p_plane = cs.contact_info.projectedPoint;

          // Actual projection target on the mesh
          chai3d::cVector3d p_proj  = cs.proj_info.projectedPoint;

          // Surface normal (use whichever one your TangentPlane uses)
          chai3d::cVector3d n_surf  = cs.contact_info.surfaceNormal; // or cs.proj_info.surfaceNormal

          // Gap/penetration: treat cs.penetration as penetration (don’t recompute from itself)
          double pen = cs.penetration;
          double gap = ctx.toolRadius - pen;

          int inC = cs.inContact ? 1 : 0;
          int btn = ctx.buttonEngaged ? 1 : 0;

          ++g_logTicks;
          // CSV (buffered; flush rarely)
          /* if (g_log.is_open() && g_logTicks % 128 == 0)
            {
              g_log << std::setprecision(10)
                    << t << ","
                    << v.x() << "," << v.y() << "," << v.z() << ","
                    << p_plane.x() << "," << p_plane.y() << "," << p_plane.z() << ","
                    << p_proj.x()  << "," << p_proj.y()  << "," << p_proj.z()  << ","
                    << n_surf.x()  << "," << n_surf.y()  << "," << n_surf.z()  << ","
                    << gap << "," << pen << ","
                    << inC << "," << btn << ","
                    << F.x() << "," << F.y() << "," << F.z()
                    << "\n";

              if ((g_logTicks % 4096) == 0) g_log.flush();
            }*/

          // 1 Hz sanity print (won't spam)
          /*double dtPrint = std::chrono::duration<double>(now - g_tLastPrint).count();
          if (dtPrint >= 1.0)
            {
              cVec3   rawPos;
              g_device->getPosition(rawPos);

              g_tLastPrint = now;
              std::cout << "[haptics] Hz=" << g_freqCounterHaptics.getFrequency()
                        << " btn=" << btn
                        << " inC=" << inC
                        << " pen=" << pen
                        << " raw=" << rawPos.str(6)
                        << " tool=" << ctx.tool_position.str(6)
                        << " p=" << p_plane.str(6)
                        << " n=" << n_surf.str(6)
                        << " tpC=" << plane.center.str(6)
                        << " tpN=" << plane.normal.str(6)
                        << " tpV=" << (plane.valid ? 1 : 0)
                        << " |F|=" << F.length()
                        << std::endl;
            }*/
        }
    }

  g_simulationFinished = true;

} ////

//------------------------------------------------------------------------------
// Cleanup
//------------------------------------------------------------------------------

void close()
{
  // stop simulation
  g_simulationRunning = false;

  g_planeRender.clear();
  if (g_log.is_open())
    g_log.close();

  // wait for haptics thread
  while (!g_simulationFinished)
    cSleepMs(100);


  g_tool->stop();
  // tool is child of world; world deletion cleans it.

  delete g_hapticsThread;
  g_hapticsThread = nullptr;

  delete g_hapticsLoop;
  g_hapticsLoop = nullptr;
    
  delete g_world;
  g_world = nullptr;

  delete g_handler;
  g_handler = nullptr;
}
