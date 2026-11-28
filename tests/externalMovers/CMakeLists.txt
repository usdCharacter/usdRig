cmake_minimum_required(VERSION 3.26)
project(RigExecExternalMoverFixture LANGUAGES CXX)

# This directory is also a standalone SDK consumer for installed-build tests.
if(NOT TARGET rigExec::rigExec)
    find_package(rigExec CONFIG REQUIRED)
endif()

# A plugin mover: its USD adapter binds the mover and declares its inputs,
# its op runs the kernel as a whole range member, and its binder turns the
# mover's declared inputs into the op's.
rigexec_add_op_plugin(testQuadraticOps NO_INSTALL BINDERS
    PLUGIN_ROOT "${CMAKE_BINARY_DIR}/test-op-plugins"
    SOURCES quadraticOps.cpp kernel.cpp
    SCHEMA schema.usda
    SCHEMA_TYPE ExternalQuadraticMover
    USD_ADAPTER mover.cpp
    FACTORY RigExecQuadraticUsdAdapter)
target_include_directories(testQuadraticOps PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
