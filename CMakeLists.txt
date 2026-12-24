cmake_minimum_required(VERSION 3.24)

project(AeroEdge-HetRT
  VERSION 1.0.0
  DESCRIPTION "Deterministic Embedded-Linux + FPGA Heterogeneous Sensor-Fusion & Online Vibration Diagnosis Engine for UAVs"
  LANGUAGES CXX
)

option(AEROEDGE_BUILD_TESTS "Build GoogleTest unit and co-simulation tests" ON)
option(AEROEDGE_ENABLE_VERILATOR "Build Verilator RTL co-simulation models" ON)
option(AEROEDGE_ENABLE_TRACE_FST "Enable FST waveform tracing in Verilator models" ON)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_program(CCACHE_PROGRAM ccache)
if(CCACHE_PROGRAM)
  set(CMAKE_CXX_COMPILER_LAUNCHER "${CCACHE_PROGRAM}")
endif()

# Strict warning flags applied strictly to project-owned C++ targets
add_library(aeroedge_strict_warnings INTERFACE)
target_compile_options(aeroedge_strict_warnings INTERFACE
  -Wall
  -Wextra
  -Wpedantic
  -Werror
  -Wshadow
  -Wconversion
  -Wsign-conversion
)

find_package(Threads REQUIRED)
find_package(Eigen3 3.4 REQUIRED NO_MODULE)

if(AEROEDGE_ENABLE_VERILATOR)
  find_package(verilator HINTS $ENV{VERILATOR_ROOT} /usr/share/verilator REQUIRED)
endif()

# ---------------------------------------------------------------------------
# Core PS (Embedded Linux C++20 RT + DSP + ESKF + SIL + Faults) library
# ---------------------------------------------------------------------------
add_library(aeroedge_core INTERFACE)
target_include_directories(aeroedge_core INTERFACE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(aeroedge_core INTERFACE
  Eigen3::Eigen
  Threads::Threads
)

# ---------------------------------------------------------------------------
# PL (Verilator RTL) co-simulation libraries
# ---------------------------------------------------------------------------
if(AEROEDGE_ENABLE_VERILATOR)
  set(VERILATE_TRACE_FLAG)
  if(AEROEDGE_ENABLE_TRACE_FST)
    set(VERILATE_TRACE_FLAG TRACE_FST)
  endif()

  # 1. Standalone axis_reg_slice primitive
  add_library(aeroedge_v_axis_reg_slice STATIC)
  verilate(aeroedge_v_axis_reg_slice
    SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/rtl/axis_reg_slice.sv
    TOP_MODULE axis_reg_slice
    PREFIX Vaxis_reg_slice
    ${VERILATE_TRACE_FLAG}
    VERILATOR_ARGS -Wall -Wno-DECLFILENAME
  )
  set_target_properties(aeroedge_v_axis_reg_slice PROPERTIES SYSTEM ON)

  # 2. Full top-level PL accelerator (aeroedge_pl_top)
  add_library(aeroedge_v_pl_top STATIC)
  verilate(aeroedge_v_pl_top
    SOURCES
      ${CMAKE_CURRENT_SOURCE_DIR}/rtl/axis_reg_slice.sv
      ${CMAKE_CURRENT_SOURCE_DIR}/rtl/biquad_notch_6ch.sv
      ${CMAKE_CURRENT_SOURCE_DIR}/rtl/spectral_energy_mon.sv
      ${CMAKE_CURRENT_SOURCE_DIR}/rtl/aeroedge_pl_top.sv
    TOP_MODULE aeroedge_pl_top
    PREFIX Vaeroedge_pl_top
    ${VERILATE_TRACE_FLAG}
    VERILATOR_ARGS -Wall
  )
  set_target_properties(aeroedge_v_pl_top PROPERTIES SYSTEM ON)

  add_library(aeroedge_pl_cosim STATIC
    sim/src/axis_smoke_harness.cpp
    sim/src/virtual_axi_dma.cpp
  )
  target_include_directories(aeroedge_pl_cosim PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/sim/include
  )
  target_link_libraries(aeroedge_pl_cosim
    PUBLIC aeroedge_core
    PRIVATE aeroedge_v_axis_reg_slice aeroedge_v_pl_top aeroedge_strict_warnings
  )
endif()

# ---------------------------------------------------------------------------
# Executables: diagnostic self-check + full heterogeneous benchmark runner
# ---------------------------------------------------------------------------
add_executable(aeroedge_rt_demo
  src/main.cpp
)
target_link_libraries(aeroedge_rt_demo PRIVATE
  aeroedge_core
  aeroedge_strict_warnings
)
if(AEROEDGE_ENABLE_VERILATOR)
  target_link_libraries(aeroedge_rt_demo PRIVATE aeroedge_pl_cosim)
  target_compile_definitions(aeroedge_rt_demo PRIVATE AEROEDGE_HAS_VERILATOR=1)
endif()

add_executable(aeroedge_benchmark
  src/benchmark_runner.cpp
)
target_link_libraries(aeroedge_benchmark PRIVATE
  aeroedge_core
  aeroedge_strict_warnings
)
if(AEROEDGE_ENABLE_VERILATOR)
  target_link_libraries(aeroedge_benchmark PRIVATE aeroedge_pl_cosim)
  target_compile_definitions(aeroedge_benchmark PRIVATE AEROEDGE_HAS_VERILATOR=1)
endif()

# ---------------------------------------------------------------------------
# Tests (GoogleTest + Verilator Co-Sim + ASan/TSan + Zero-Alloc Hot-Path)
# ---------------------------------------------------------------------------
if(AEROEDGE_BUILD_TESTS)
  enable_testing()
  find_package(GTest REQUIRED)
  include(GoogleTest)

  add_executable(aeroedge_smoke_tests
    tests/test_env_smoke.cpp
  )
  target_link_libraries(aeroedge_smoke_tests PRIVATE
    aeroedge_core
    aeroedge_strict_warnings
    GTest::gtest_main
  )
  if(AEROEDGE_ENABLE_VERILATOR)
    target_link_libraries(aeroedge_smoke_tests PRIVATE aeroedge_pl_cosim)
    target_compile_definitions(aeroedge_smoke_tests PRIVATE AEROEDGE_HAS_VERILATOR=1)
  endif()
  gtest_discover_tests(aeroedge_smoke_tests)

  if(AEROEDGE_ENABLE_VERILATOR)
    add_executable(aeroedge_pl_cosim_tests
      tests/test_pl_rtl_cosim.cpp
    )
    target_link_libraries(aeroedge_pl_cosim_tests PRIVATE
      aeroedge_core
      aeroedge_pl_cosim
      aeroedge_strict_warnings
      GTest::gtest_main
    )
    gtest_discover_tests(aeroedge_pl_cosim_tests)
  endif()

  add_executable(aeroedge_ps_rt_eskf_tests
    tests/test_rt_spsc_and_eskf.cpp
  )
  target_link_libraries(aeroedge_ps_rt_eskf_tests PRIVATE
    aeroedge_core
    aeroedge_strict_warnings
    GTest::gtest_main
  )
  gtest_discover_tests(aeroedge_ps_rt_eskf_tests)

  add_executable(aeroedge_hal_tests
    tests/test_zynq_uio_hal.cpp
  )
  target_link_libraries(aeroedge_hal_tests PRIVATE
    aeroedge_core
    aeroedge_strict_warnings
    GTest::gtest_main
  )
  gtest_discover_tests(aeroedge_hal_tests)

  add_executable(aeroedge_zero_alloc_test
    tests/test_zero_alloc_hotpath.cpp
  )
  target_link_libraries(aeroedge_zero_alloc_test PRIVATE
    aeroedge_core
    aeroedge_strict_warnings
  )
  add_test(NAME RtHotPath.ZeroHeapAllocationProof COMMAND aeroedge_zero_alloc_test)
endif()
