#!/bin/bash
# bin/run_ovrig.sh -- build (when needed) and launch the ovRig app.
#
# Usage:
#   bin/run_ovrig.sh                  # the rolling-ball tutorial, animate workspace
#   bin/run_ovrig.sh [ovrig args...]  # any ovrig arguments, e.g.
#                                     #   --layer my.usda --workspace rig.graph
#   bin/run_ovrig.sh --no-build ...   # launch what is already built
#
# Needs a configured build tree with the OpenUSD build of ovRig's C++
# libraries (bin/build_rigexec.sh makes one) and a Rust toolchain. Each step
# is a no-op when nothing changed, so relaunching is quick.
#
# CARGO picks the cargo to use; otherwise the first rustup toolchain whose
# rustc and rust-objcopy both run is taken, then the one on PATH.
# OVSTORAGE_ROOT, when set, enables the ovstorage SDK in the build tree
# (see ovrig/CMakeLists.txt). RIGEXEC_BUILD_DIR picks the build tree, as
# for the other helpers here. macOS and Linux; on Windows see
# ovrig/docs/architecture.md.
set -euo pipefail
. "$(dirname "${BASH_SOURCE[0]:-$0}")/_env.sh"

BUILD_FIRST=1
if [ "${1:-}" = "--no-build" ]; then
    BUILD_FIRST=0
    shift
fi

# With no arguments, open the tutorial. Paths given by the caller are left
# alone, so they resolve against the caller's own working directory.
if [ $# -eq 0 ]; then
    set -- --layer "$RIG/docs/examples/tutorial_rolling_ball.usda" \
           --workspace animate --size 1600x900
fi

LIB_DIR="$_RIGEXEC_BUILD/ovrig/lib"
APP="$RIG/ovrig/target/release/ovrig"
NATIVE_LIBS="ovrigScene ovrigRender ovrigGraph ovrigDeform ovrigStorage ovrigLive"

# A cargo whose own rustc actually runs: a package-manager rustc can be
# broken (a missing libLLVM, say) while a rustup toolchain works. Cargo
# strips the app with the toolchain's rust-objcopy, so one whose
# rust-objcopy cannot start does not count as working either: the build
# would succeed but warn about stripping on every run.
find_cargo() {
    local candidate dir sysroot objcopy oc
    for candidate in "${CARGO:-}" \
                     "$(rustup which cargo 2>/dev/null || true)" \
                     "$HOME"/.rustup/toolchains/stable-*/bin/cargo \
                     "$HOME"/.rustup/toolchains/*/bin/cargo \
                     "$(command -v cargo 2>/dev/null || true)"; do
        [ -n "$candidate" ] && [ -x "$candidate" ] || continue
        dir="$(dirname "$candidate")"
        [ -x "$dir/rustc" ] || continue
        "$dir/rustc" --version >/dev/null 2>&1 || continue
        sysroot="$("$dir/rustc" --print sysroot 2>/dev/null || true)"
        objcopy=""
        for oc in "$sysroot"/lib/rustlib/*/bin/rust-objcopy; do
            if [ -x "$oc" ]; then
                objcopy="$oc"
                break
            fi
        done
        if [ -n "$objcopy" ] && ! "$objcopy" --version >/dev/null 2>&1; then
            continue
        fi
        printf '%s\n' "$candidate"
        return 0
    done
    return 1
}

if [ "$BUILD_FIRST" -eq 1 ]; then
    if [ ! -f "$_RIGEXEC_BUILD/CMakeCache.txt" ]; then
        echo "ERROR: no build tree at $_RIGEXEC_BUILD." >&2
        echo "       Run bin/build_rigexec.sh first (it needs the OpenUSD" >&2
        echo "       install beside the checkout; see README.md)." >&2
        exit 1
    fi
    # An SDK named in the environment wins over a tree configured without
    # it: reconfigure once, so the storage library is built on the SDK
    # instead of answering "local files only" at run time.
    if [ -n "${OVSTORAGE_ROOT:-}" ]; then
        _ovrig_cache_with="$(sed -n 's/^OVRIG_WITH_OVSTORAGE:BOOL=//p' \
            "$_RIGEXEC_BUILD/CMakeCache.txt")"
        _ovrig_cache_root="$(sed -n 's/^OVSTORAGE_ROOT:PATH=//p' \
            "$_RIGEXEC_BUILD/CMakeCache.txt")"
        if [ "$_ovrig_cache_with" != "ON" ] || \
           [ "$_ovrig_cache_root" != "$OVSTORAGE_ROOT" ]; then
            echo "Enabling the ovstorage SDK (OVSTORAGE_ROOT)..." >&2
            if ! cmake -S "$RIG" -B "$_RIGEXEC_BUILD" \
                    -DOVRIG_WITH_OVSTORAGE=ON \
                    "-DOVSTORAGE_ROOT=$OVSTORAGE_ROOT" >/dev/null; then
                echo "ERROR: configuring with OVSTORAGE_ROOT failed; run" >&2
                echo "       cmake -S \"$RIG\" -B \"$_RIGEXEC_BUILD\"" >&2
                echo "           -DOVRIG_WITH_OVSTORAGE=ON" >&2
                echo "           -DOVSTORAGE_ROOT=\"$OVSTORAGE_ROOT\"" >&2
                echo "       to see why." >&2
                exit 1
            fi
        fi
    fi
    echo "Building ovRig's C++ libraries..." >&2
    # shellcheck disable=SC2086  # the target list splits on purpose
    if ! cmake --build "$_RIGEXEC_BUILD" --target $NATIVE_LIBS >/dev/null; then
        echo "ERROR: building the C++ libraries failed; run" >&2
        echo "       cmake --build \"$_RIGEXEC_BUILD\" --target $NATIVE_LIBS" >&2
        echo "       to see why." >&2
        exit 1
    fi

    if ! CARGO_BIN="$(find_cargo)"; then
        echo "ERROR: no working Rust toolchain found." >&2
        echo "       Install one from https://rustup.rs, or set CARGO=/path/to/cargo." >&2
        exit 1
    fi
    # The toolchain's own rustc, not whichever is first on PATH.
    export PATH="$(dirname "$CARGO_BIN"):$PATH"
    echo "Building the ovrig app..." >&2
    OVRIG_NATIVE_LIB_DIR="$LIB_DIR" "$CARGO_BIN" build --release --quiet \
        --manifest-path "$RIG/ovrig/Cargo.toml" -p ovrig-app --features native-scene
fi

if [ ! -x "$APP" ]; then
    echo "ERROR: $APP not built; run without --no-build." >&2
    exit 1
fi

# A Cargo build's run path does not reach the app, so the loader needs the
# library directory too (ovrig/docs/architecture.md).
case "$(uname -s)" in
    Darwin) export DYLD_LIBRARY_PATH="$LIB_DIR:${DYLD_LIBRARY_PATH:-}" ;;
    *)      export LD_LIBRARY_PATH="$LIB_DIR:${LD_LIBRARY_PATH:-}" ;;
esac

exec "$APP" "$@"
