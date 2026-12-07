// Copyright 2024 Pixar
// Licensed under the terms set forth in the LICENSE.txt file available at
// https://openusd.org/license.
////////////////////////////////////////////////////////////////////////

// OpenUSD's pxr_library() generates this file; this build does not use that
// macro, so it is checked in. It tells TfScriptModuleLoader which Python
// modules must be loaded before an extension wraps anything -- without them
// the Gf and Vt values the bindings return have no Python converters.
//
// Both extensions compile this file, each with its own MFB_ALT_PACKAGE_NAME
// (noodlesCore, noodlesRender) and MFB_PACKAGE_NAME: TF_WRAP_MODULE loads
// the dependencies registered under MFB_ALT_PACKAGE_NAME, so each extension
// registers itself under that name. The module names are the extensions'
// import paths in the top-level UsdNoodles package, not pxr.UsdNoodles; see
// CMakeLists.txt.

#include "pxr/pxr.h"
#include "pxr/base/tf/registryManager.h"
#include "pxr/base/tf/scriptModuleLoader.h"
#include "pxr/base/tf/token.h"

#include <vector>

#define USDNOODLES_STRINGIZE_IMPL(x) #x
#define USDNOODLES_STRINGIZE(x) USDNOODLES_STRINGIZE_IMPL(x)

PXR_NAMESPACE_OPEN_SCOPE

TF_REGISTRY_FUNCTION(TfScriptModuleLoader) {
    // List of direct dependencies for this library. Neither extension uses
    // an imaging or scene library: the render extension draws through GLEW.
    const std::vector<TfToken> reqs = {
        TfToken("tf"),
        TfToken("gf"),
        TfToken("vt")
    };
    TfScriptModuleLoader::GetInstance().
        RegisterLibrary(
            TfToken(USDNOODLES_STRINGIZE(MFB_ALT_PACKAGE_NAME)),
            TfToken("UsdNoodles.native._"
                    USDNOODLES_STRINGIZE(MFB_PACKAGE_NAME)),
            reqs);
}

PXR_NAMESPACE_CLOSE_SCOPE
