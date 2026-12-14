// Links the ovRig C++ libraries when a native feature is on. The libraries
// come from the CMake build (`<build>/ovrig/lib`), named by
// OVRIG_NATIVE_LIB_DIR. Without a native feature nothing is linked and the
// safe crates use their null implementations.
use std::env;

fn main() {
    println!("cargo:rerun-if-env-changed=OVRIG_NATIVE_LIB_DIR");
    let native = env::var_os("CARGO_FEATURE_NATIVE").is_some();
    if !native {
        return;
    }
    let dir = match env::var("OVRIG_NATIVE_LIB_DIR") {
        Ok(dir) if !dir.is_empty() => dir,
        _ => panic!(
            "the `native` feature needs OVRIG_NATIVE_LIB_DIR: the CMake build's ovrig/lib directory"
        ),
    };
    println!("cargo:rustc-link-search=native={dir}");
    for lib in [
        "ovrigRender",
        "ovrigGraph",
        "ovrigDeform",
        "ovrigStorage",
        "ovrigLive",
    ] {
        println!("cargo:rustc-link-lib=dylib={lib}");
    }
    if env::var_os("CARGO_FEATURE_NATIVE_SCENE").is_some() {
        println!("cargo:rustc-link-lib=dylib=ovrigScene");
    }
    // Link arguments from this script reach only this crate, so binaries
    // that use these libraries find them at run time through the loader
    // path: LD_LIBRARY_PATH on Linux, PATH on Windows, DYLD_LIBRARY_PATH on
    // macOS, all pointed at the same directory.
}
