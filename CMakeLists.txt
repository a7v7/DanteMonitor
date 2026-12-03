cmake_minimum_required(VERSION 3.16)
project(DanteMonitor CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Optional ASIO support. The SDK is not part of this repository.
set(ASIOSDK_DIR "" CACHE PATH "Steinberg ASIO SDK root; leave empty to build without ASIO")

if(WIN32)
  enable_language(RC)
  add_executable(DanteMonitor WIN32 src/main.cpp res/app.rc)
  target_compile_definitions(DanteMonitor PRIVATE UNICODE _UNICODE NOMINMAX)
  target_link_libraries(DanteMonitor PRIVATE comctl32 ole32 shell32)
  if(ASIOSDK_DIR)
    if(NOT EXISTS "${ASIOSDK_DIR}/common/iasiodrv.h")
      message(FATAL_ERROR "ASIOSDK_DIR does not contain common/iasiodrv.h: ${ASIOSDK_DIR}")
    endif()
    target_compile_definitions(DanteMonitor PRIVATE DM_ASIO)
    target_include_directories(DanteMonitor SYSTEM PRIVATE "${ASIOSDK_DIR}/common")
    target_link_libraries(DanteMonitor PRIVATE advapi32)
  endif()
  if(MSVC)
    target_compile_options(DanteMonitor PRIVATE /W3 /utf-8)
    # manifest is embedded via app.rc
    target_link_options(DanteMonitor PRIVATE /MANIFEST:NO)
    set_property(TARGET DanteMonitor PROPERTY MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
  else()
    target_compile_options(DanteMonitor PRIVATE -Wall -Wno-unused-function)
    target_link_options(DanteMonitor PRIVATE -municode -static -s)
  endif()
endif()

# Host-side unit test for the drift/FIFO core (runs anywhere).
add_executable(drift_test test/drift_test.cpp)
if(NOT MSVC)
  target_compile_options(drift_test PRIVATE -O2)
endif()
enable_testing()
add_test(NAME drift_test COMMAND drift_test)

# Sample format conversion used by the ASIO code (runs anywhere).
add_executable(convert_test test/convert_test.cpp)
add_test(NAME convert_test COMMAND convert_test)
