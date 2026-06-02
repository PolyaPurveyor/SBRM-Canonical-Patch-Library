cmake_minimum_required (VERSION 3.0.0)
project (SBRM_Lib)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
# C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_BUILD_TYPE Debug)
# -------------------------------------------------------------------
# External deps: CHAI3D + ODE module
# -------------------------------------------------------------------

set(CHAI3D_ROOT "/home/kalu/Documents/Engineering/Code/chai3d" CACHE PATH "Path to CHAI3D root")
#set(ODE_SOURCE_DIR "/home/kalu/Documents/Engineering/Code/chai3d/modules/ODE" CACHE PATH "Path to chai3d ODE module source")

if(CHAI3D_ROOT)
  list(APPEND CMAKE_PREFIX_PATH "${CHAI3D_ROOT}/bin")
endif()

# Find Core dependencies
find_package(chai3d 3.3 REQUIRED CONFIG)
find_package(glfw3 REQUIRED)
find_library(LIBUSB_LIBRARY usb-1.0 REQUIRED)
# --- MANUAL OPENGL/GLU FIND ---
# We find them individually because COMPONENTS GLU is failing for you
find_package(OpenGL REQUIRED)
find_library(GLU_LIBRARY GLU REQUIRED)
include_directories(${OPENGL_INCLUDE_DIR})
set(CGAL_ROOT "/opt/CGAL" CACHE PATH "Path to CGAL install prefix")
list(APPEND CMAKE_PREFIX_PATH "${CGAL_ROOT}")
find_package(CGAL CONFIG REQUIRED)
# ------------------------------

# Find Force Dimension Libraries
find_library(DHD_LIBRARY dhd REQUIRED PATHS "/home/kalu/Documents/Engineering/Code/sdk-3.17.6/lib/release/lin-x86_64-gcc/")
find_library(DRD_LIBRARY drd REQUIRED PATHS "/home/kalu/Documents/Engineering/Code/sdk-3.17.6/lib/release/lin-x86_64-gcc/")

# ODE configuration
#set(CHAI3D_ODE_BUILD_EXAMPLES OFF CACHE BOOL "Build CHAI3D-ODE examples" FORCE)
#add_subdirectory("${ODE_SOURCE_DIR}" "${CMAKE_BINARY_DIR}/chai3d-ODE-build")

# -------------------------------------------------------------------
# SBRM sources / headers
# -------------------------------------------------------------------
file(GLOB_RECURSE SBRM_ALL_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cc" "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp")
file(GLOB_RECURSE SBRM_APP_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/app/*.cc" "${CMAKE_CURRENT_SOURCE_DIR}/src/app/*.cpp")

set(SBRM_LIB_SOURCES ${SBRM_ALL_SOURCES})
list(REMOVE_ITEM SBRM_LIB_SOURCES ${SBRM_APP_SOURCES})

set(SBRM_MAIN "${CMAKE_CURRENT_SOURCE_DIR}/src/app/main.cc")
if(NOT EXISTS "${SBRM_MAIN}")
  set(SBRM_MAIN "${CMAKE_CURRENT_SOURCE_DIR}/src/app/main.cpp")
endif()

set(SBRM_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/include")
set(SBRM_PLANAR_TEST "${CMAKE_CURRENT_SOURCE_DIR}/src/app/planar_wall_test.cc")
if(EXISTS "${SBRM_PLANAR_TEST}")
  list(REMOVE_ITEM SBRM_LIB_SOURCES "${SBRM_PLANAR_TEST}")
endif()

# -------------------------------------------------------------------
# SBRM_Lib static library
# -------------------------------------------------------------------
add_library(SBRM_Lib STATIC ${SBRM_LIB_SOURCES})

target_include_directories(SBRM_Lib
  PUBLIC
    "${SBRM_INCLUDE_DIR}"
    ${CHAI3D_INCLUDE_DIRS}
)

# Link everything to the library
target_link_libraries(SBRM_Lib
  PUBLIC
    CGAL::CGAL
    chai3d
    ${OPENGL_LIBRARIES}
    ${GLU_LIBRARY}
    ${DHD_LIBRARY}
    ${DRD_LIBRARY}
    ${LIBUSB_LIBRARY}
    rt dl pthread
)

if(CHAI3D_DEFINITIONS)
  target_compile_definitions(SBRM_Lib PUBLIC ${CHAI3D_DEFINITIONS})
endif()

# -------------------------------------------------------------------
# Executable(s)
# -------------------------------------------------------------------
if(EXISTS "${SBRM_MAIN}")
  add_executable(sbrm_demo "${SBRM_MAIN}")
  target_link_libraries(sbrm_demo PRIVATE SBRM_Lib)
endif()

if(EXISTS "${SBRM_PLANAR_TEST}")
  add_executable(planar_wall_test "${SBRM_PLANAR_TEST}")

  if (TARGET glfw)
    target_link_libraries(planar_wall_test PRIVATE glfw)
  elseif (TARGET glfw3::glfw)
    target_link_libraries(planar_wall_test PRIVATE glfw3::glfw)
  endif()

  target_link_libraries(planar_wall_test PRIVATE SBRM_Lib)
endif()
