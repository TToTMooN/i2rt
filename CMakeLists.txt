cmake_minimum_required(VERSION 3.17)
project(i2rt_rt LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# --- Options ---
option(I2RT_BUILD_TESTS "Build C++ unit tests" OFF)

# --- nanobind (Python bindings) ---
find_package(Python COMPONENTS Interpreter Development.Module REQUIRED)

# Fetch nanobind
include(FetchContent)
FetchContent_Declare(
  nanobind
  GIT_REPOSITORY https://github.com/wjakob/nanobind.git
  GIT_TAG        v2.4.0
  GIT_SHALLOW    ON
)
FetchContent_MakeAvailable(nanobind)

# --- Find MuJoCo (from pip-installed mujoco package) ---
execute_process(
  COMMAND ${Python_EXECUTABLE} -c "import mujoco, os; print(os.path.dirname(mujoco.__file__))"
  OUTPUT_VARIABLE MUJOCO_DIR
  OUTPUT_STRIP_TRAILING_WHITESPACE
  RESULT_VARIABLE MUJOCO_FOUND_RESULT
)

if(MUJOCO_FOUND_RESULT EQUAL 0 AND MUJOCO_DIR)
  set(MUJOCO_INCLUDE_DIR "${MUJOCO_DIR}/include")
  # MuJoCo ships as libmujoco.so.X.Y.Z — use glob to find it.
  file(GLOB MUJOCO_LIBRARY "${MUJOCO_DIR}/libmujoco.so*")
  list(GET MUJOCO_LIBRARY 0 MUJOCO_LIBRARY)
  set(I2RT_HAS_MUJOCO TRUE)
  message(STATUS "MuJoCo found at: ${MUJOCO_DIR}")
  message(STATUS "MuJoCo include: ${MUJOCO_INCLUDE_DIR}")
  message(STATUS "MuJoCo library: ${MUJOCO_LIBRARY}")
else()
  set(I2RT_HAS_MUJOCO FALSE)
  message(WARNING "MuJoCo not found — building without MujocoModelProvider")
endif()

# --- i2rt_rt static library (core C++ code) ---
set(I2RT_CORE_SOURCES
  cpp/src/dm_frame_codec.cpp
  cpp/src/socketcan_transport.cpp
  cpp/src/simulated_transport.cpp
  cpp/src/runtime.cpp
  cpp/src/sim/dm_motor_model.cpp
)

if(I2RT_HAS_MUJOCO)
  list(APPEND I2RT_CORE_SOURCES
    cpp/src/mujoco_model_provider.cpp
    cpp/src/sim/mujoco_plant.cpp
    cpp/src/sim/sim_backend.cpp
    cpp/src/sim/mujoco_sim_responder.cpp
  )
endif()

add_library(i2rt_rt_core STATIC ${I2RT_CORE_SOURCES})
target_include_directories(i2rt_rt_core PUBLIC cpp/include)
target_compile_features(i2rt_rt_core PUBLIC cxx_std_20)
set_target_properties(i2rt_rt_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

if(I2RT_HAS_MUJOCO)
  target_include_directories(i2rt_rt_core PUBLIC ${MUJOCO_INCLUDE_DIR})
  target_link_libraries(i2rt_rt_core PUBLIC ${MUJOCO_LIBRARY})
  target_compile_definitions(i2rt_rt_core PUBLIC I2RT_HAS_MUJOCO=1)
  # Set RPATH so the module can find libmujoco at runtime.
  get_filename_component(MUJOCO_LIB_DIR ${MUJOCO_LIBRARY} DIRECTORY)
endif()

# --- nanobind Python module ---
nanobind_add_module(i2rt_rt
  cpp/src/bindings/pybind_module.cpp
)
target_link_libraries(i2rt_rt PRIVATE i2rt_rt_core)

if(I2RT_HAS_MUJOCO)
  # Set RPATH so the module finds libmujoco at runtime.
  # $ORIGIN/../mujoco works for pip-installed packages (both in site-packages/).
  # Also include the absolute path for development builds.
  set_target_properties(i2rt_rt PROPERTIES
    BUILD_RPATH "${MUJOCO_LIB_DIR}"
    INSTALL_RPATH "$ORIGIN/mujoco;${MUJOCO_LIB_DIR}"
  )
endif()

# Install the module at the root of the Python package (not in a subdirectory)
install(TARGETS i2rt_rt LIBRARY DESTINATION .)

# --- dm_sim_server standalone binary ---
if(I2RT_BUILD_TESTS)
  add_executable(dm_sim_server cpp/src/sim/dm_sim_server.cpp)
  target_link_libraries(dm_sim_server PRIVATE i2rt_rt_core)
endif()

# --- Tests (optional) ---
if(I2RT_BUILD_TESTS)
  FetchContent_Declare(
    Catch2
    GIT_REPOSITORY https://github.com/catchorg/Catch2.git
    GIT_TAG        v3.7.1
    GIT_SHALLOW    ON
  )
  FetchContent_MakeAvailable(Catch2)

  enable_testing()

  add_executable(test_dm_frame_codec cpp/tests/test_dm_frame_codec.cpp)
  target_link_libraries(test_dm_frame_codec PRIVATE i2rt_rt_core Catch2::Catch2WithMain)
  add_test(NAME test_dm_frame_codec COMMAND test_dm_frame_codec)

  add_executable(test_transport cpp/tests/test_transport.cpp)
  target_link_libraries(test_transport PRIVATE i2rt_rt_core Catch2::Catch2WithMain)
  add_test(NAME test_transport COMMAND test_transport)

  add_executable(test_runtime cpp/tests/test_runtime.cpp)
  target_link_libraries(test_runtime PRIVATE i2rt_rt_core Catch2::Catch2WithMain)
  add_test(NAME test_runtime COMMAND test_runtime)
endif()
