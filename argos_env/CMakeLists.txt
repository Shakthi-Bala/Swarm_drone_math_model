cmake_minimum_required(VERSION 3.10)
project(swarm_show_env CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# ARGoS (binary .deb installs into /usr) and Buzz (source install into /usr/local)
find_path(ARGOS_INCLUDE_DIR argos3/core/config.h REQUIRED)
find_library(ARGOS_CORE argos3core_simulator PATH_SUFFIXES argos3 REQUIRED)
find_library(ARGOS_ENTITIES argos3plugin_simulator_entities PATH_SUFFIXES argos3 REQUIRED)
find_library(ARGOS_GENERIC argos3plugin_simulator_genericrobot PATH_SUFFIXES argos3 REQUIRED)
find_library(ARGOS_SPIRI argos3plugin_simulator_spiri PATH_SUFFIXES argos3 REQUIRED)
find_library(ARGOS_BUZZ argos3plugin_simulator_buzz PATH_SUFFIXES argos3 REQUIRED)
find_path(BUZZ_INCLUDE_DIR buzz/buzzvm.h REQUIRED)
find_path(LUA_INCLUDE_DIR lua.h PATH_SUFFIXES lua5.3 lua5.4 lua REQUIRED)
find_library(BUZZ_LIBRARY buzz REQUIRED)

add_library(swarm_show MODULE
  plugin/show_controller.h plugin/show_controller.cpp
  plugin/show_loop_functions.h plugin/show_loop_functions.cpp
  plugin/formations.h plugin/formations.cpp
  plugin/orca.h plugin/orca.cpp)
target_include_directories(swarm_show PRIVATE ${ARGOS_INCLUDE_DIR} ${BUZZ_INCLUDE_DIR} ${LUA_INCLUDE_DIR})
target_link_libraries(swarm_show
  ${ARGOS_BUZZ} ${ARGOS_SPIRI} ${ARGOS_GENERIC} ${ARGOS_ENTITIES} ${ARGOS_CORE} ${BUZZ_LIBRARY})

# Standalone check of the ORCA solver: ctest --test-dir build
enable_testing()
add_executable(orca_test tests/orca_test.cpp plugin/orca.cpp)
target_include_directories(orca_test PRIVATE ${ARGOS_INCLUDE_DIR} ${LUA_INCLUDE_DIR})
target_link_libraries(orca_test ${ARGOS_CORE})
add_test(NAME orca COMMAND orca_test)
