# Generates the C++ headers of the .rigexec FlatBuffers schemas at build
# time. The headers static_assert the runtime headers vendored under
# thirdparty/flatbuffers, so only flatc of that exact release may write them.
#
# RIGEXEC_FLATC names a flatc binary of that release. When it is empty, a
# matching flatc on PATH is used; otherwise flatc is built for the host from
# the FlatBuffers sources at RIGEXEC_FLATBUFFERS_SOURCE_DIR, which are
# fetched from RIGEXEC_FLATBUFFERS_GIT_REPOSITORY when that is empty too.
#
# Defines rigExecFlatBuffersHeaders, which writes
#   ${RIGEXEC_FLATBUFFERS_GENERATED_INCLUDE_DIR}/rigExecBinary/generated/*.h
# The directory sits under the build's reserved runtime-generated/ payload
# root, so the include manifests name it with that component and an installed
# SDK carries the headers beside its manifests.

set(RIGEXEC_FLATBUFFERS_VERSION "25.12.19")
set(RIGEXEC_FLATC "" CACHE FILEPATH
    "flatc ${RIGEXEC_FLATBUFFERS_VERSION}; found on PATH or built when empty")
set(RIGEXEC_FLATBUFFERS_SOURCE_DIR "" CACHE PATH
    "FlatBuffers v${RIGEXEC_FLATBUFFERS_VERSION} sources to build flatc from; fetched when empty")
set(RIGEXEC_FLATBUFFERS_GIT_REPOSITORY "https://github.com/google/flatbuffers.git"
    CACHE STRING "Where to fetch the FlatBuffers sources flatc is built from")

set(RIGEXEC_FLATBUFFERS_GENERATED_INCLUDE_DIR
    "${CMAKE_BINARY_DIR}/runtime-generated/flatbuffers")
set(_rigexec_fbs_out "${RIGEXEC_FLATBUFFERS_GENERATED_INCLUDE_DIR}/rigExecBinary/generated")
# The include manifests are written at generate time and their relocation
# checks that every named directory exists.
file(MAKE_DIRECTORY "${_rigexec_fbs_out}")

set(_rigexec_flatc "${RIGEXEC_FLATC}")
set(_rigexec_flatc_depends "")
if (NOT _rigexec_flatc)
    find_program(RIGEXEC_FLATC_ON_PATH flatc)
    mark_as_advanced(RIGEXEC_FLATC_ON_PATH)
    if (RIGEXEC_FLATC_ON_PATH)
        execute_process(COMMAND "${RIGEXEC_FLATC_ON_PATH}" --version
            OUTPUT_VARIABLE _rigexec_flatc_version_text
            OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
        if (_rigexec_flatc_version_text STREQUAL "flatc version ${RIGEXEC_FLATBUFFERS_VERSION}")
            set(_rigexec_flatc "${RIGEXEC_FLATC_ON_PATH}")
        endif()
    endif()
endif()

if (_rigexec_flatc)
    execute_process(COMMAND "${_rigexec_flatc}" --version
        OUTPUT_VARIABLE _rigexec_flatc_version_text
        OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    if (NOT _rigexec_flatc_version_text STREQUAL "flatc version ${RIGEXEC_FLATBUFFERS_VERSION}")
        message(FATAL_ERROR "${_rigexec_flatc} reports '${_rigexec_flatc_version_text}'; "
            "flatc version ${RIGEXEC_FLATBUFFERS_VERSION} is required")
    endif()
else()
    # Built as a separate host project, so a cross build still runs it and
    # none of FlatBuffers' own options or targets reach this one.
    include(ExternalProject)
    set(_rigexec_flatc_build "${CMAKE_BINARY_DIR}/flatc-build")
    if (RIGEXEC_FLATBUFFERS_SOURCE_DIR)
        set(_rigexec_flatc_source SOURCE_DIR "${RIGEXEC_FLATBUFFERS_SOURCE_DIR}")
    else()
        set(_rigexec_flatc_source
            GIT_REPOSITORY "${RIGEXEC_FLATBUFFERS_GIT_REPOSITORY}"
            GIT_TAG "v${RIGEXEC_FLATBUFFERS_VERSION}"
            GIT_SHALLOW TRUE
            SOURCE_DIR "${CMAKE_BINARY_DIR}/flatc-src")
    endif()
    if (CMAKE_CONFIGURATION_TYPES)
        set(_rigexec_flatc "${_rigexec_flatc_build}/Release/flatc${CMAKE_EXECUTABLE_SUFFIX}")
    else()
        set(_rigexec_flatc "${_rigexec_flatc_build}/flatc${CMAKE_EXECUTABLE_SUFFIX}")
    endif()
    ExternalProject_Add(rigExecFlatc
        ${_rigexec_flatc_source}
        BINARY_DIR "${_rigexec_flatc_build}"
        CMAKE_ARGS
            -DCMAKE_BUILD_TYPE=Release
            -DFLATBUFFERS_BUILD_TESTS=OFF
            -DFLATBUFFERS_BUILD_FLATLIB=OFF
            -DFLATBUFFERS_BUILD_FLATHASH=OFF
            -DFLATBUFFERS_INSTALL=OFF
        BUILD_COMMAND "${CMAKE_COMMAND}" --build <BINARY_DIR> --config Release --target flatc
        INSTALL_COMMAND ""
        UPDATE_COMMAND ""
        BUILD_BYPRODUCTS "${_rigexec_flatc}")
    set(_rigexec_flatc_depends rigExecFlatc)
endif()

set(_rigexec_fbs_schemas
    "${CMAKE_CURRENT_SOURCE_DIR}/libs/rigExecBinary/rigexec.fbs"
    "${CMAKE_CURRENT_SOURCE_DIR}/libs/rigExecBinary/presentation.fbs")
set(RIGEXEC_FLATBUFFERS_GENERATED_HEADERS
    "${_rigexec_fbs_out}/rigexec_generated.h"
    "${_rigexec_fbs_out}/presentation_generated.h")
# --reflect-types emits the type tables RigExecFormatOpen bounds a buffer
# with before the verifier reads it.
add_custom_command(OUTPUT ${RIGEXEC_FLATBUFFERS_GENERATED_HEADERS}
    COMMAND "${CMAKE_COMMAND}"
        "-DSCHEMA=${CMAKE_CURRENT_SOURCE_DIR}/libs/rigExecBinary/rigexec.fbs"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/lintFlatBuffersSchema.cmake"
    COMMAND "${_rigexec_flatc}" --cpp --cpp-std c++17 --scoped-enums --gen-object-api
        --object-prefix RigExecWire --object-suffix ""
        --cpp-field-case-style lower --warnings-as-errors --reflect-types
        --include-prefix rigExecBinary/generated/ --keep-prefix
        -o "${_rigexec_fbs_out}" ${_rigexec_fbs_schemas}
    DEPENDS ${_rigexec_fbs_schemas} ${_rigexec_flatc_depends}
        "${CMAKE_CURRENT_SOURCE_DIR}/cmake/lintFlatBuffersSchema.cmake"
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    COMMENT "Generating the .rigexec FlatBuffers headers"
    VERBATIM)
add_custom_target(rigExecFlatBuffersHeaders DEPENDS ${RIGEXEC_FLATBUFFERS_GENERATED_HEADERS})
