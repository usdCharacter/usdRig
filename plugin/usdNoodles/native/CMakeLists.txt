# The noodles library, built from the fork vendored under noodles/.
#
# noodles/ is this project's fork of facebookexperimental/noodles (see
# noodles/LICENSE.txt); its own CMakeLists.txt is not vendored, so the
# sources are listed here. Nothing of noodles is downloaded.
#
# It is built as two static, position-independent libraries, each linked
# into one Python extension module, so no separate noodles shared library
# ships and NOODLES_STATIC keeps noodles/core/api.h from marking the classes
# dllimport on Windows:
#
#   noodles_core   -> _noodlesCore    data types, layout, spatial index and
#                                     link geometry; no OpenGL anywhere
#   noodles_render -> _noodlesRender  GL render managers, text layout,
#                                     vertex generation and caches
#
# _noodlesRender links noodles_core too, so both extensions hold a copy of
# the core code. That is safe because the core sources keep no mutable
# static state (only const lookup tables), and the Python classes of the
# core types are registered once, by _noodlesCore, in the process-wide
# Boost.Python converter registry that _noodlesRender's functions use.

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

# -- The noodles libraries ----------------------------------------------------

# tools/check_internal_includes.py reads this list: the _noodlesCore closure
# (these sources, core/*.cpp beside this file and every header they reach)
# must reach no OpenGL, GLEW or USD imaging header and no noodles header
# outside the core set. Keep it one source per line.
set(_noodles_core_sources
    noodles/core/Animator.cpp
    noodles/core/GraphLayout.cpp
    noodles/core/NodeData.cpp
    noodles/core/NodeLayout.cpp
    noodles/core/RenderConfig.cpp
    noodles/render/LinkGeometry.cpp
    noodles/spatial/SpatialIndex.cpp
)

# NodeVertex.cpp sits in noodles/core but sets up GL vertex attributes, so
# it belongs to the render library.
set(_noodles_render_sources
    noodles/core/NodeVertex.cpp
    noodles/render/FontAtlas.cpp
    noodles/render/GraphNodeRenderer.cpp
    noodles/render/IconRenderManager.cpp
    noodles/render/IconVertexCache.cpp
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
)

add_library(noodles_core STATIC ${_noodles_core_sources})
target_include_directories(noodles_core PUBLIC "${_noodles_dir}")
target_compile_definitions(noodles_core PUBLIC NOODLES_STATIC)
# Vendored library: it keeps its own floating-point codegen, like the
# extensions that link it; see cmake/rigexec_flags.cmake.
set_target_properties(noodles_core PROPERTIES
    POSITION_INDEPENDENT_CODE ON
    RIGEXEC_VENDORED TRUE)

add_library(noodles_render STATIC ${_noodles_render_sources})
# stb_image is header-only; exactly one translation unit provides it.
set_source_files_properties(noodles/render/FontAtlas.cpp PROPERTIES
    COMPILE_DEFINITIONS STB_IMAGE_IMPLEMENTATION)
target_include_directories(noodles_render
    PRIVATE "${_noodles_stb_dir}" "${_noodles_rapidjson_dir}")
# GLEW_NO_GLU is public because the noodles render headers include
# <GL/glew.h>, whichever GLEW provides it.
target_compile_definitions(noodles_render PUBLIC GLEW_NO_GLU)
target_link_libraries(noodles_render PUBLIC
    noodles_core OpenGL::GL ${_noodles_glew})
set_target_properties(noodles_render PROPERTIES
    POSITION_INDEPENDENT_CODE ON
    RIGEXEC_VENDORED TRUE)

# -- The Python extension modules ---------------------------------------------
#
# Each extension carries moduleDeps.cpp itself, compiled with its own
# package names: TF_WRAP_MODULE defines PyInit_<MFB_PACKAGE_NAME>, which must
# match the file name, and loads the Python modules registered for
# MFB_ALT_PACKAGE_NAME before wrapping anything. The extensions are built
# into UsdNoodles/native, the package that imports them; core.py and
# render.py there are their only importers.

function(_usdnoodles_add_extension name library)
    string(REGEX REPLACE "^_" "" _package "${name}")
    add_library(${name} MODULE ${ARGN} moduleDeps.cpp)
    target_link_libraries(${name} PRIVATE ${library} tf gf vt python)
    target_compile_definitions(${name} PRIVATE
        MFB_PACKAGE_NAME=${_package}
        MFB_ALT_PACKAGE_NAME=${_package}
        MFB_PACKAGE_MODULE=UsdNoodles)
    # Vendored editor: this target keeps its own floating-point codegen. It
    # carries the root contraction-family directory policy like every
    # scope, and the exact-FP finalization walk exempts it through this
    # marker; see cmake/rigexec_flags.cmake.
    set_target_properties(${name} PROPERTIES RIGEXEC_VENDORED TRUE)
    set_target_properties(${name} PROPERTIES
        PREFIX ""
        LIBRARY_OUTPUT_DIRECTORY "${_usdnoodles_package_dir}/native")
    if (WIN32)
        set_target_properties(${name} PROPERTIES SUFFIX ".pyd")
    elseif (APPLE)
        set_target_properties(${name} PROPERTIES SUFFIX ".so")
    endif()
    install(TARGETS ${name}
        LIBRARY DESTINATION "${_usdnoodles_install_dir}/native")
endfunction()

_usdnoodles_add_extension(_noodlesCore noodles_core
    core/module.cpp
    core/wrapGraphLayout.cpp
    core/wrapLinkGeometry.cpp
    core/wrapNodeData.cpp
    core/wrapSpatial.cpp)

_usdnoodles_add_extension(_noodlesRender noodles_render
    render/module.cpp
    render/wrapRenderManagers.cpp
    render/wrapRendering.cpp
    render/wrapTextLayout.cpp
    render/wrapVertexCache.cpp)
