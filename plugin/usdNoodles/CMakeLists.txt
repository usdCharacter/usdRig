
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")

set(_usdnoodles_package_dir "${CMAKE_BINARY_DIR}/python/UsdNoodles")
set(_usdnoodles_install_dir "${RIGEXEC_INSTALL_PYTHONDIR}/UsdNoodles")

# The noodles library is this project's fork, vendored under native/noodles
# and built from there; nothing is downloaded for it. A prebuilt noodles
# (the NOODLES_ROOT prefix this file used to search) would be upstream's,
# not the fork, so it is no longer looked for. native/ also builds the two
# Python extensions, _noodlesCore and _noodlesRender, into
# ${_usdnoodles_package_dir}/native and installs them.
add_subdirectory(native)

set(_usdnoodles_matching
    PATTERN ".*" EXCLUDE
    PATTERN "__pycache__" EXCLUDE
    PATTERN "noodles" EXCLUDE
    # The C++ beside native/'s Python facades. file(COPY) would still
    # create these directories, empty, without the excludes.
    REGEX "/native/(core|render)$" EXCLUDE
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
        "-DKEEP=native/_noodlesCore;native/_noodlesRender"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/stagePackage.cmake"
    COMMENT "Staging the UsdNoodles package"
    VERBATIM)

install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/"
    DESTINATION "${_usdnoodles_install_dir}"
    FILES_MATCHING ${_usdnoodles_matching})
