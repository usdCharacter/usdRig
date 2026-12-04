# The noodles library, built from the fork vendored under noodles/.
#
# noodles/ is this project's fork of facebookexperimental/noodles (see
# noodles/LICENSE.txt); its own CMakeLists.txt is not vendored, so the
# sources are listed here. Nothing of noodles is downloaded.
#
# The library is static and position-independent: it is linked into the
# Python extension module, so no separate noodles shared library ships
# beside it and NOODLES_STATIC keeps noodles/core/api.h from marking the
# classes dllimport on Windows.

set(_noodles_dir "${CMAKE_CURRENT_SOURCE_DIR}/noodles")

# -- Third-party libraries the rendering sources need ------------------------
#
# GLEW (GL loading), stb_image (atlas and icon PNGs) and RapidJSON (atlas
# metrics) are not vendored. Each is taken from the system when it is
# installed (the libglew-dev, libstb-dev and rapidjson-dev packages on
# Debian and Ubuntu) and fetched at the commit upstream noodles pinned
# otherwise; FETCHCONTENT_FULLY_DISCONNECTED=ON turns a missing one into a
# configure error instead of a download.
include(FetchContent)

find_package(GLEW QUIET)
if (GLEW_FOUND)
    set(_noodles_glew GLEW::GLEW)
else()
    message(STATUS "usdNoodles: GLEW not found; fetching glew-2.2.0")
    FetchContent_Declare(glew
        URL "https://github.com/nigels-com/glew/releases/download/glew-2.2.0/glew-2.2.0.zip"
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
        SOURCE_SUBDIR _no_cmake_project)
    FetchContent_MakeAvailable(glew)
    add_library(glew_static STATIC "${glew_SOURCE_DIR}/src/glew.c")
    target_include_directories(glew_static PUBLIC "${glew_SOURCE_DIR}/include")
    target_compile_definitions(glew_static PUBLIC GLEW_STATIC)
    target_link_libraries(glew_static PUBLIC OpenGL::GL)
    # GLEW built from source includes <GL/glu.h> unless GLEW_NO_GLU is
    # defined. Nothing here calls a GLU function, and hosts without the GLU
    # development headers cannot build it otherwise. Its objects are
    # archived statically and linked into a shared object, so they need
    # -fPIC: x86-64 rejects the PC-relative relocations against the
    # exported __glew* globals when producing a shared object.
    target_compile_definitions(glew_static PUBLIC GLEW_NO_GLU)
    set_target_properties(glew_static PROPERTIES
        POSITION_INDEPENDENT_CODE ON
        RIGEXEC_VENDORED TRUE)
    set(_noodles_glew glew_static)
endif()

find_path(NOODLES_STB_INCLUDE_DIR stb_image.h PATH_SUFFIXES stb)
if (NOODLES_STB_INCLUDE_DIR)
    set(_noodles_stb_dir "${NOODLES_STB_INCLUDE_DIR}")
else()
    message(STATUS "usdNoodles: stb_image.h not found; fetching stb")
    # stb has no tagged releases; upstream noodles pins this full commit.
    FetchContent_Declare(stb
        GIT_REPOSITORY https://github.com/nothings/stb.git
        GIT_TAG 31c1ad37456438565541f4919958214b6e762fb4
        SOURCE_SUBDIR _no_cmake_project)
    FetchContent_MakeAvailable(stb)
    set(_noodles_stb_dir "${stb_SOURCE_DIR}")
endif()

find_path(NOODLES_RAPIDJSON_INCLUDE_DIR rapidjson/document.h)
if (NOODLES_RAPIDJSON_INCLUDE_DIR)
    set(_noodles_rapidjson_dir "${NOODLES_RAPIDJSON_INCLUDE_DIR}")
else()
    message(STATUS "usdNoodles: RapidJSON not found; fetching v1.1.0")
    # SOURCE_SUBDIR keeps RapidJSON's own project (docs, examples, tests)
    # out of this build; only its headers are used.
    FetchContent_Declare(rapidjson
        GIT_REPOSITORY https://github.com/Tencent/rapidjson.git
        GIT_TAG v1.1.0
        GIT_SHALLOW TRUE
        SOURCE_SUBDIR _no_cmake_project)
    FetchContent_MakeAvailable(rapidjson)
    set(_noodles_rapidjson_dir "${rapidjson_SOURCE_DIR}/include")
endif()

# -- The noodles library -----------------------------------------------------

add_library(noodles STATIC
    noodles/core/Animator.cpp
    noodles/core/GraphLayout.cpp
    noodles/core/NodeData.cpp
    noodles/core/NodeLayout.cpp
    noodles/core/NodeVertex.cpp
    noodles/core/RenderConfig.cpp
    noodles/render/FontAtlas.cpp
    noodles/render/GraphNodeRenderer.cpp
    noodles/render/IconRenderManager.cpp
    noodles/render/IconVertexCache.cpp
    noodles/render/LinkGeometry.cpp
    noodles/render/LinkRenderManager.cpp
    noodles/render/NodeRenderManager.cpp
    noodles/render/NodeTransformFrame.cpp
    noodles/render/NodeVertexCache.cpp
    noodles/render/Profiler.cpp
    noodles/render/ShaderLibrary.cpp
    noodles/render/StickerRenderer.cpp
    noodles/render/TextLayout.cpp
    noodles/render/TextRenderManager.cpp
    noodles/render/TextVertexCache.cpp
    noodles/render/VertexGenerator.cpp
    noodles/spatial/SpatialIndex.cpp)
# stb_image is header-only; exactly one translation unit provides it.
set_source_files_properties(noodles/render/FontAtlas.cpp PROPERTIES
    COMPILE_DEFINITIONS STB_IMAGE_IMPLEMENTATION)
target_include_directories(noodles
    PUBLIC "${_noodles_dir}"
    PRIVATE "${_noodles_stb_dir}" "${_noodles_rapidjson_dir}")
# GLEW_NO_GLU is public because the noodles render headers include
# <GL/glew.h>, whichever GLEW provides it.
target_compile_definitions(noodles PUBLIC NOODLES_STATIC GLEW_NO_GLU)
target_link_libraries(noodles PUBLIC OpenGL::GL ${_noodles_glew})
# Vendored library: it keeps its own floating-point codegen, like the
# extension that links it; see cmake/rigexec_flags.cmake.
set_target_properties(noodles PROPERTIES
    POSITION_INDEPENDENT_CODE ON
    RIGEXEC_VENDORED TRUE)
