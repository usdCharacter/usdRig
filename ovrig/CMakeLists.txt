# ovRig native libraries. Each library's public surface is one C header under
# include/ovrig/; everything else in a library directory is private to it.
# The Rust app (ovrig/Cargo.toml) links these through ovrig-sys.
#
# Dependency rules (checked by ovrig/tools/check_layers.py):
#   ovrigAbi     -> nothing
#   ovrigRender  -> ovrigAbi (+ ovrtx SDK or Metal, privately)
#   ovrigDeform  -> ovrigAbi (+ CUDA driver and Warp AOT modules, privately)
#   ovrigGraph   -> ovrigAbi (+ vendored noodles core, privately)
#   ovrigScene   -> ovrigAbi (+ rigExec, rigExecScene, OpenUSD and the ovlive
#                   host API, privately)
#   ovrigLive    -> ovrigAbi (+ the ovlive client's C ABI, privately)
# No ovRig library links another ovRig library except ovrigAbi.

option(OVRIG_WITH_OVRTX "Build the ovrtx render backend (needs OVRTX_ROOT and OVSTAGE_ROOT)" OFF)
set(OVRTX_ROOT "" CACHE PATH "Unpacked ovrtx SDK package (lib/cmake/ovrtx)")
set(OVSTAGE_ROOT "" CACHE PATH "Unpacked ovstage package that ovrtx pins (lib/cmake/ovstage)")
option(OVRIG_WITH_WARP "Build the Warp AOT preview kernels (needs WARP_ROOT and CUDA)" OFF)
set(WARP_ROOT "" CACHE PATH "Warp package root (warp/native/aot.h)")

add_library(ovrigAbi INTERFACE)
target_include_directories(ovrigAbi INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/libs/ovrigAbi/include>)
target_compile_features(ovrigAbi INTERFACE c_std_11)

function(ovrig_library name)
    add_library(${name} SHARED ${ARGN})
    target_include_directories(${name}
        PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/libs/${name}/include>
        PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/libs/${name}/src)
    target_link_libraries(${name} PUBLIC ovrigAbi)
    target_compile_definitions(${name} PRIVATE OVRIG_BUILDING_LIBRARY)
    set_target_properties(${name} PROPERTIES
        CXX_VISIBILITY_PRESET hidden
        VISIBILITY_INLINES_HIDDEN ON
        LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/ovrig/lib
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/ovrig/lib
        ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/ovrig/lib)
endfunction()

# ---- ovrigRender ----------------------------------------------------------
set(_ovrig_render_sources
    libs/ovrigRender/src/render.cpp
    libs/ovrigRender/src/cudaDriver.cpp
    libs/ovrigRender/src/cudaBridge.cpp
    libs/ovrigRender/src/presenterD3D12.cpp
    libs/ovrigRender/src/presenterVulkan.cpp
    libs/ovrigRender/backends/null/nullBackend.cpp
    libs/ovrigRender/backends/ovrtx/ovrtxBackend.cpp
    libs/ovrigRender/backends/metal/metalBackend.cpp)
# The Metal backend reads the stage through OpenUSD, so it builds on macOS
# with RIGEXEC_WITH_USD; anywhere else the stub (metalBackend.cpp) reports it
# unavailable.
if (APPLE AND RIGEXEC_WITH_USD)
    enable_language(OBJCXX)
    list(REMOVE_ITEM _ovrig_render_sources
        libs/ovrigRender/backends/metal/metalBackend.cpp)
    list(APPEND _ovrig_render_sources
        libs/ovrigRender/backends/metal/metalBackend.mm
        libs/ovrigRender/backends/metal/sceneData.cpp
        libs/ovrigRender/src/presenterMetal.mm)
    set(_ovrig_with_metal ON)
else()
    set(_ovrig_with_metal OFF)
endif()
ovrig_library(ovrigRender ${_ovrig_render_sources})
if (WIN32)
    # The D3D12 presenter; the CUDA driver is loaded at run time.
    target_link_libraries(ovrigRender PRIVATE d3d12 dxgi d3dcompiler)
endif()
if (NOT WIN32 AND NOT APPLE)
    target_link_libraries(ovrigRender PRIVATE ${CMAKE_DL_LIBS})
endif()
# The Vulkan presenter: the default on Linux once it has run on a Linux GPU;
# off for now. Needs the Vulkan headers and glslc (the root project's
# find_package(Vulkan)); the loader is opened at run time.
option(OVRIG_WITH_VULKAN_PRESENTER "Build ovrigRender's Vulkan presenter" OFF)
if (OVRIG_WITH_VULKAN_PRESENTER)
    if (NOT TARGET Vulkan::Headers OR NOT TARGET Vulkan::glslc)
        message(FATAL_ERROR
            "OVRIG_WITH_VULKAN_PRESENTER needs the Vulkan headers and glslc")
    endif()
    set(_ovrig_present_shaders ${CMAKE_CURRENT_SOURCE_DIR}/libs/ovrigRender/src/shaders)
    set(_ovrig_present_generated ${CMAKE_CURRENT_BINARY_DIR}/generated/ovrigRender)
    file(MAKE_DIRECTORY ${_ovrig_present_generated})
    set(_ovrig_present_spirv)
    foreach (_stage vert frag)
        set(_spv ${_ovrig_present_generated}/present.${_stage}.spv.inc)
        add_custom_command(
            OUTPUT ${_spv}
            COMMAND Vulkan::glslc --target-env=vulkan1.2 -mfmt=num
                    -o ${_spv} ${_ovrig_present_shaders}/present.${_stage}
            DEPENDS ${_ovrig_present_shaders}/present.${_stage}
            VERBATIM)
        list(APPEND _ovrig_present_spirv ${_spv})
    endforeach()
    target_sources(ovrigRender PRIVATE ${_ovrig_present_spirv})
    target_include_directories(ovrigRender PRIVATE ${_ovrig_present_generated})
    target_link_libraries(ovrigRender PRIVATE Vulkan::Headers)
    target_compile_definitions(ovrigRender PRIVATE OVRIG_HAVE_VULKAN_PRESENTER)
endif()
if (OVRIG_WITH_OVRTX)
    # The SDK is NVIDIA-licensed and never vendored: point OVRTX_ROOT and
    # OVSTAGE_ROOT at the packages you unpacked (docs/ovrtx.md). ovrtx's own
    # package config checks that ovstage is the release it was built with.
    # OVRTX_ROOT and OVSTAGE_ROOT double as find_package's <Package>_ROOT
    # hints, which point at the same packages.
    if (POLICY CMP0144)
        cmake_policy(SET CMP0144 NEW)
    endif()
    if (NOT OVRTX_ROOT OR NOT OVSTAGE_ROOT)
        message(FATAL_ERROR "OVRIG_WITH_OVRTX needs OVRTX_ROOT and OVSTAGE_ROOT")
    endif()
    find_package(ovstage CONFIG REQUIRED
        PATHS "${OVSTAGE_ROOT}/lib/cmake/ovstage" NO_DEFAULT_PATH)
    find_package(ovrtx CONFIG REQUIRED
        PATHS "${OVRTX_ROOT}/lib/cmake/ovrtx" NO_DEFAULT_PATH)
    target_link_libraries(ovrigRender PRIVATE ovrtx::ovrtx_static ovstage::ovstage_static)
    # The packages' bin/ directories hold the runtime plugins; the backend
    # passes them to ovstage and ovrtx. OVRIG_OVRTX_BIN and OVRIG_OVSTAGE_BIN
    # override them at run time for a moved install.
    target_compile_definitions(ovrigRender PRIVATE OVRIG_HAVE_OVRTX
        OVRIG_OVRTX_BIN_DIR="${OVRTX_ROOT}/bin"
        OVRIG_OVSTAGE_BIN_DIR="${OVSTAGE_ROOT}/bin")
endif()
if (_ovrig_with_metal)
    # Objective-C++ with ARC for the Metal and AppKit sides; the scene store
    # is plain C++ over OpenUSD, private to this library. Default visibility
    # shares OpenUSD's type_infos with Sdf and Usd, as ovrigScene does; the C
    # header stays the API.
    set_source_files_properties(
        libs/ovrigRender/backends/metal/metalBackend.mm
        libs/ovrigRender/src/presenterMetal.mm
        PROPERTIES COMPILE_OPTIONS "-fobjc-arc")
    set_target_properties(ovrigRender PROPERTIES
        CXX_VISIBILITY_PRESET default
        OBJCXX_VISIBILITY_PRESET default
        VISIBILITY_INLINES_HIDDEN OFF)
    target_link_libraries(ovrigRender PRIVATE
        tf gf vt sdf usd usdGeom usdShade usdLux geomUtil pxOsd
        "-framework Metal" "-framework MetalFX" "-framework QuartzCore" "-framework AppKit"
        "-framework Foundation" "-framework ImageIO" "-framework CoreGraphics")
    target_compile_definitions(ovrigRender PRIVATE OVRIG_HAVE_METAL)
endif()

# ---- ovrigDeform ----------------------------------------------------------
ovrig_library(ovrigDeform libs/ovrigDeform/src/deform.cpp)
if (OVRIG_WITH_WARP)
    if (NOT WARP_ROOT)
        message(FATAL_ERROR "OVRIG_WITH_WARP needs WARP_ROOT")
    endif()
    find_package(CUDAToolkit REQUIRED)
    target_include_directories(ovrigDeform PRIVATE "${WARP_ROOT}")
    target_link_libraries(ovrigDeform PRIVATE CUDA::cuda_driver)
    target_compile_definitions(ovrigDeform PRIVATE OVRIG_HAVE_WARP)
endif()

# ---- ovrigGraph (UsdNoodles core, GL-free) --------------------------------
set(_noodles ${CMAKE_CURRENT_SOURCE_DIR}/libs/ovrigGraph/thirdparty/noodles)
add_library(ovrigNoodles STATIC
    ${_noodles}/core/Animator.cpp
    ${_noodles}/core/GraphLayout.cpp
    ${_noodles}/core/NodeData.cpp
    ${_noodles}/core/NodeLayout.cpp
    ${_noodles}/core/RenderConfig.cpp
    ${_noodles}/render/LinkGeometry.cpp
    ${_noodles}/spatial/SpatialIndex.cpp)
target_include_directories(ovrigNoodles PUBLIC ${_noodles})
target_compile_definitions(ovrigNoodles PUBLIC NOODLES_STATIC)
set_target_properties(ovrigNoodles PROPERTIES POSITION_INDEPENDENT_CODE ON
    RIGEXEC_VENDORED TRUE)
ovrig_library(ovrigGraph libs/ovrigGraph/src/graph.cpp)
target_link_libraries(ovrigGraph PRIVATE ovrigNoodles)

# ---- ovrigStorage (open, save and browse through ovstorage) ---------------
#   ovrigStorage -> ovrigAbi (+ the ovstorage SDK's C sources, privately)
option(OVRIG_WITH_OVSTORAGE "Build ovrigStorage on the ovstorage SDK (needs OVSTORAGE_ROOT)" OFF)
set(OVSTORAGE_ROOT "" CACHE PATH "Unpacked ovstorage SDK package (c-source/, plugins/)")
ovrig_library(ovrigStorage
    libs/ovrigStorage/src/storage.cpp
    libs/ovrigStorage/src/address.cpp
    libs/ovrigStorage/src/engine.cpp)
# ovrig/storage.h is the whole surface: the SDK's own C API stays inside.
set_target_properties(ovrigStorage PROPERTIES
    C_VISIBILITY_PRESET hidden
    WINDOWS_EXPORT_ALL_SYMBOLS OFF)
if (OVRIG_WITH_OVSTORAGE)
    # The SDK is Apache-2.0 and never vendored: point OVSTORAGE_ROOT at the
    # package you unpacked. It ships its storage library as C sources for
    # the consumer to compile, so they build into this library from there;
    # its provider plugins are loaded at run time from plugins/, which
    # ovrig_storage_desc_t::plugin_dir overrides for a moved install.
    if (NOT OVSTORAGE_ROOT)
        message(FATAL_ERROR "OVRIG_WITH_OVSTORAGE needs OVSTORAGE_ROOT")
    endif()
    file(GLOB _ovrig_ovstorage_sources CONFIGURE_DEPENDS
        "${OVSTORAGE_ROOT}/c-source/src/*.c")
    if (NOT _ovrig_ovstorage_sources)
        message(FATAL_ERROR
            "OVSTORAGE_ROOT has no c-source/src/*.c: ${OVSTORAGE_ROOT}")
    endif()
    target_sources(ovrigStorage PRIVATE ${_ovrig_ovstorage_sources})
    target_include_directories(ovrigStorage PRIVATE
        "${OVSTORAGE_ROOT}/c-source/include")
    if (NOT WIN32)
        find_package(Threads REQUIRED)
        target_link_libraries(ovrigStorage PRIVATE Threads::Threads ${CMAKE_DL_LIBS})
    endif()
    target_compile_definitions(ovrigStorage PRIVATE OVRIG_HAVE_OVSTORAGE
        OVRIG_OVSTORAGE_PLUGIN_DIR="${OVSTORAGE_ROOT}/plugins")
    if (RIGEXEC_BUILD_TESTS)
        # Local files only, in a scratch directory under the build tree;
        # OVRIG_STORAGE_TEST_NETWORK=1 adds one anonymous https read.
        add_executable(testOvrigStorage libs/tests/testOvrigStorage.cpp)
        target_link_libraries(testOvrigStorage PRIVATE ovrigStorage)
        set_target_properties(testOvrigStorage PROPERTIES
            RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/ovrig/lib)
        rigexec_add_test(NAME testOvrigStorage COMMAND testOvrigStorage
            "${CMAKE_CURRENT_BINARY_DIR}/testOvrigStorage")
    endif()
endif()

# ---- ovrigLive (live sessions through ovlive) ------------------------------
#   ovrigLive -> ovrigAbi (+ the ovlive client's C ABI, privately)
option(OVRIG_WITH_OVLIVE "Build live sessions on the ovlive client (needs OVLIVE_ROOT)" OFF)
set(OVLIVE_ROOT "" CACHE PATH "ovlive client package built for this OpenUSD (bin/, lib/, include/, resources/)")
ovrig_library(ovrigLive
    libs/ovrigLive/src/live.cpp
    libs/ovrigLive/src/engine.cpp)
# Links the ovlive client into `target`. The package is Apache-2.0 and never
# vendored: point OVLIVE_ROOT at one built against the same OpenUSD, compiler
# and runtime as this tree (its C++ host API crosses the library boundary).
# On Windows the import is delay-loaded, so a build with live sessions still
# starts where the package is missing, and the library is taken from
# $OVRIG_OVLIVE_ROOT/bin, else OVLIVE_ROOT/bin, whatever PATH says.
function(ovrig_use_ovlive target)
    if (NOT OVLIVE_ROOT)
        message(FATAL_ERROR "OVRIG_WITH_OVLIVE needs OVLIVE_ROOT")
    endif()
    if (NOT EXISTS "${OVLIVE_ROOT}/include/omni/usd/live/Live.h")
        message(FATAL_ERROR
            "OVLIVE_ROOT has no include/omni/usd/live/Live.h: ${OVLIVE_ROOT}")
    endif()
    target_include_directories(${target} PRIVATE "${OVLIVE_ROOT}/include")
    target_compile_definitions(${target} PRIVATE OVRIG_HAVE_OVLIVE
        OVRIG_OVLIVE_ROOT_DIR="${OVLIVE_ROOT}")
    if (WIN32)
        target_link_libraries(${target} PRIVATE
            "${OVLIVE_ROOT}/lib/omni_usd_live.lib" delayimp)
        target_link_options(${target} PRIVATE "/DELAYLOAD:omni_usd_live.dll")
    else()
        find_library(_ovrig_ovlive_library omni_usd_live
            PATHS "${OVLIVE_ROOT}/lib" "${OVLIVE_ROOT}/bin" NO_DEFAULT_PATH REQUIRED)
        get_filename_component(_ovrig_ovlive_dir "${_ovrig_ovlive_library}" DIRECTORY)
        target_link_libraries(${target} PRIVATE "${_ovrig_ovlive_library}")
        set_property(TARGET ${target} APPEND PROPERTY BUILD_RPATH "${_ovrig_ovlive_dir}")
    endif()
endfunction()
if (OVRIG_WITH_OVLIVE)
    ovrig_use_ovlive(ovrigLive)
endif()
if (RIGEXEC_BUILD_TESTS)
    # The stub's answers without the option. With it: the runtime starting
    # and stopping, an endpoint, and a connect to a closed loopback port. No
    # service is needed; OVRIG_LIVE_TEST_ENDPOINT=host:port (with
    # OVRIG_LIVE_TEST_TOKEN) adds a real session against one.
    add_executable(testOvrigLive libs/tests/testOvrigLive.cpp)
    target_link_libraries(testOvrigLive PRIVATE ovrigLive)
    set_target_properties(testOvrigLive PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/ovrig/lib)
    rigexec_add_test(NAME testOvrigLive COMMAND testOvrigLive)
endif()

# ---- ovrigScene (needs OpenUSD) -------------------------------------------
if (RIGEXEC_WITH_USD)
    # TouchPose's posed-mesh picking is RigExec's own geometry, compiled in
    # alone: the rest of rigExecImaging is Hydra, which ovRig does not use.
    set(_ovrig_touch_mesh ${rigExec_SOURCE_DIR}/libs/rigExecImaging/touchPoseMesh.cpp)
    ovrig_library(ovrigScene
        libs/ovrigScene/src/scene.cpp
        libs/ovrigScene/src/animLayers.cpp
        libs/ovrigScene/src/curves.cpp
        libs/ovrigScene/src/files.cpp
        libs/ovrigScene/src/guides.cpp
        libs/ovrigScene/src/layerText.cpp
        libs/ovrigScene/src/live.cpp
        libs/ovrigScene/src/opinionStack.cpp
        libs/ovrigScene/src/select.cpp
        libs/ovrigScene/src/subsets.cpp
        libs/ovrigScene/src/surface.cpp
        libs/ovrigScene/src/touch.cpp
        libs/ovrigScene/src/warm.cpp
        libs/ovrigScene/src/weights.cpp
        ${_ovrig_touch_mesh})
    # rigExecScene's interface source registers the USD scene translation in
    # this library, so RigExec evaluates stage rigs here.
    target_link_libraries(ovrigScene PRIVATE rigExec rigExecScene work)
    # VtValue tells held types apart by their type_info. With hidden
    # visibility, macOS gives this library its own type_info for OpenUSD's
    # templates and enums (SdfListOp<SdfReference>, SdfSpecifier), so the
    # list ops it authors look foreign to Sdf and Pcp, and the ones Sdf
    # reads from a file look foreign here. The C header stays the
    # library's only API; default visibility shares those type_infos.
    set_target_properties(ovrigScene PROPERTIES
        CXX_VISIBILITY_PRESET default
        VISIBILITY_INLINES_HIDDEN OFF)
    # Hidden visibility keeps the TouchPose class private to this library.
    if (NOT MSVC)
        set_source_files_properties(${_ovrig_touch_mesh} PROPERTIES
            COMPILE_OPTIONS "-fvisibility=hidden")
    endif()
    # A build-tree run registers RigExec's schema from here.
    target_compile_definitions(ovrigScene PRIVATE
        RIGEXEC_SCHEMA_RESOURCE_DIR="${rigExec_BINARY_DIR}/usd/rigExecSchema/resources")
    # A session's live layer is opened and composed here, through ovlive's
    # C++ host API; without the option a join answers OVRIG_UNAVAILABLE and
    # only the stand-in layer of the tests can be joined.
    if (OVRIG_WITH_OVLIVE)
        ovrig_use_ovlive(ovrigScene)
    endif()
endif()

# ---- Tests ----------------------------------------------------------------
if (RIGEXEC_BUILD_TESTS)
    add_executable(testOvrigHeaders libs/tests/testOvrigHeaders.c)
    target_link_libraries(testOvrigHeaders PRIVATE ovrigRender ovrigDeform ovrigGraph ovrigLive)
    if (RIGEXEC_WITH_USD)
        target_link_libraries(testOvrigHeaders PRIVATE ovrigScene)
    else()
        # The header still compiles without the library; the test calls
        # nothing from it.
        target_include_directories(testOvrigHeaders PRIVATE libs/ovrigScene/include)
    endif()
    set_target_properties(testOvrigHeaders PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON
        C_EXTENSIONS OFF)
    rigexec_add_test(NAME testOvrigHeaders COMMAND testOvrigHeaders)

    add_executable(testOvrigGraph libs/tests/testOvrigGraph.cpp)
    target_link_libraries(testOvrigGraph PRIVATE ovrigGraph)
    rigexec_add_test(NAME testOvrigGraph COMMAND testOvrigGraph)

    add_executable(testOvrigRenderNull libs/tests/testOvrigRenderNull.cpp)
    target_link_libraries(testOvrigRenderNull PRIVATE ovrigRender)
    rigexec_add_test(NAME testOvrigRenderNull COMMAND testOvrigRenderNull)

    # Windows finds a DLL beside the executable, so the tests sit with the
    # libraries.
    set_target_properties(testOvrigHeaders testOvrigGraph testOvrigRenderNull PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/ovrig/lib)

    if (_ovrig_with_metal)
        # Needs a Mac's GPU: CI's runners are Linux, so it runs on a
        # developer's Mac (docs/metal.md) as an ordinary test.
        add_executable(smokeOvrigRenderMetal libs/tests/smokeOvrigRenderMetal.mm)
        set_source_files_properties(libs/tests/smokeOvrigRenderMetal.mm
            PROPERTIES COMPILE_OPTIONS "-fobjc-arc")
        target_link_libraries(smokeOvrigRenderMetal PRIVATE ovrigRender
            "-framework AppKit")
        set_target_properties(smokeOvrigRenderMetal PROPERTIES
            RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/ovrig/lib)
        rigexec_add_test(NAME smokeOvrigRenderMetal COMMAND smokeOvrigRenderMetal
            "${CMAKE_CURRENT_BINARY_DIR}/smokeOvrigRenderMetal")
    endif()

    if (OVRIG_WITH_OVRTX)
        # Needs an RTX GPU: run by hand on one (docs/ovrtx.md), never in CI,
        # which builds without the SDK. Not registered with ctest.
        add_executable(smokeOvrigRenderOvrtx libs/tests/smokeOvrigRenderOvrtx.cpp)
        target_link_libraries(smokeOvrigRenderOvrtx PRIVATE ovrigRender)
        set_target_properties(smokeOvrigRenderOvrtx PROPERTIES
            RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/ovrig/lib)
    endif()

    if (RIGEXEC_WITH_USD)
        # Drives ovrigScene through its C header only, on the arm example, the
        # picker example, the biped's IK/FK limbs, the space switch example
        # and a small shot for composition arcs.
        add_executable(testOvrigScene libs/tests/testOvrigScene.cpp)
        target_link_libraries(testOvrigScene PRIVATE ovrigScene)
        set_target_properties(testOvrigScene PROPERTIES
            RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/ovrig/lib)
        rigexec_add_test(NAME testOvrigScene COMMAND testOvrigScene
            "${rigExec_SOURCE_DIR}/examples/ArmRig.usda"
            "${rigExec_SOURCE_DIR}/docs/examples/picker.usda"
            "${rigExec_SOURCE_DIR}/examples/biped/Biped_stack.usda"
            "${rigExec_SOURCE_DIR}/docs/examples/space_switch.usda"
            "${CMAKE_CURRENT_SOURCE_DIR}/libs/tests/arcs.usda"
            "${CMAKE_CURRENT_SOURCE_DIR}/libs/tests/touch.usda"
            "${rigExec_SOURCE_DIR}/tests/fixtures/anim_layers.usda"
            "${rigExec_SOURCE_DIR}/docs/examples/pose_interpolator.usda"
            "${rigExec_SOURCE_DIR}/examples/ArmShotAnim.usda"
            "${CMAKE_CURRENT_BINARY_DIR}/testOvrigSceneFiles")
        # The one test that reads what the scene library authored back
        # through OpenUSD's own UsdGeomSubset, and the other way about.
        add_executable(testOvrigSubsets libs/tests/testOvrigSubsets.cpp)
        target_link_libraries(testOvrigSubsets PRIVATE ovrigScene tf vt sdf usd usdGeom)
        set_target_properties(testOvrigSubsets PROPERTIES
            RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/ovrig/lib)
        rigexec_add_test(NAME testOvrigSubsets COMMAND testOvrigSubsets
            "${CMAKE_CURRENT_BINARY_DIR}/testOvrigSubsetsFiles")
        if (OVRIG_WITH_OVLIVE)
            # One participant of a real session, for a run by hand against
            # a Live Edit service (docs/architecture.md). Not registered
            # with ctest, which has no service.
            add_executable(smokeOvrigLiveSession libs/tests/smokeOvrigLiveSession.cpp)
            target_link_libraries(smokeOvrigLiveSession PRIVATE ovrigLive ovrigScene)
            set_target_properties(smokeOvrigLiveSession PROPERTIES
                RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/ovrig/lib)
        endif()
    endif()

    # The root's labelling pass sees only its own directory's tests.
    rigexec_label_tests()
endif()
