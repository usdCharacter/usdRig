
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")

set(_usdnoodles_package_dir "${CMAKE_BINARY_DIR}/python/UsdNoodles")
set(_usdnoodles_install_dir "${RIGEXEC_INSTALL_PYTHONDIR}/UsdNoodles")

# The noodles library is this project's fork, vendored under native/noodles
# and built from there; nothing is downloaded for it. A prebuilt noodles
# (the NOODLES_ROOT prefix this file used to search) would be upstream's,
# not the fork, so it is no longer looked for.
add_subdirectory(native)

set(_usdnoodles_definitions
    MFB_PACKAGE_NAME=usdNoodles
    MFB_ALT_PACKAGE_NAME=usdNoodles
    MFB_PACKAGE_MODULE=UsdNoodles)

# The extension carries moduleDeps.cpp itself: with the prim registry gone
# there is no separate usdNoodles shared library to hold it, and the
# TfScriptModuleLoader registration only has to run before the module wraps
# anything, which a static registry function in the same object guarantees.
add_library(_usdNoodles MODULE
    moduleDeps.cpp
    bindings/module.cpp
    bindings/wrapGraphLayout.cpp
    bindings/wrapLinkGeometry.cpp
    bindings/wrapNodeData.cpp
    bindings/wrapRenderManagers.cpp
    bindings/wrapRendering.cpp
    bindings/wrapSpatial.cpp
    bindings/wrapTextLayout.cpp
    bindings/wrapVertexCache.cpp)
target_include_directories(_usdNoodles PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>)
target_link_libraries(_usdNoodles PRIVATE
    noodles
    garch glf hio js tf gf vt sdf usd plug
    python)
target_compile_definitions(_usdNoodles PRIVATE ${_usdnoodles_definitions})
# Vendored editor: this target keeps its own floating-point codegen. It
# carries the root contraction-family directory policy like every scope, and
# the exact-FP finalization walk exempts it through this marker; see
# cmake/rigexec_flags.cmake.
set_target_properties(_usdNoodles PROPERTIES RIGEXEC_VENDORED TRUE)
set_target_properties(_usdNoodles PROPERTIES
    PREFIX ""
    LIBRARY_OUTPUT_DIRECTORY "${_usdnoodles_package_dir}")
if (WIN32)
    set_target_properties(_usdNoodles PROPERTIES SUFFIX ".pyd")
elseif (APPLE)
    set_target_properties(_usdNoodles PROPERTIES SUFFIX ".so")
endif()

set(_usdnoodles_matching
    PATTERN ".*" EXCLUDE
    PATTERN "__pycache__" EXCLUDE
    PATTERN "bindings" EXCLUDE
    PATTERN "noodles" EXCLUDE
    PATTERN "*.py"
    PATTERN "*.json"
    PATTERN "*.png"
    PATTERN "*.glsl"
    PATTERN "LICENSE.txt"
    PATTERN "NOODLES_LICENSE.txt"
    PATTERN "THIRD_PARTY_LICENSES.txt")

# A standalone target (not POST_BUILD) so editing a .py file restages it even
add_custom_target(usdNoodles_python_package ALL
    COMMAND "${CMAKE_COMMAND}"
        "-DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}"
        "-DPACKAGE_DIR=${_usdnoodles_package_dir}"
        "-DMATCHING=${_usdnoodles_matching}"
        "-DKEEP_PREFIX=_usdNoodles"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/stagePackage.cmake"
    COMMENT "Staging the UsdNoodles package"
    VERBATIM)

install(TARGETS _usdNoodles
    LIBRARY DESTINATION "${_usdnoodles_install_dir}")
install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/"
    DESTINATION "${_usdnoodles_install_dir}"
    FILES_MATCHING ${_usdnoodles_matching})
