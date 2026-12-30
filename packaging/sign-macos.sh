#!/bin/bash
# Code-sign a usdRig macOS bundle (the usdRigView.app inside $1) and,
# when notary credentials are present, notarize and staple it.
#
#   packaging/sign-macos.sh dist/usdRig-1.2.0-macos-arm64
#
# Inputs (environment):
#   MACOS_SIGNING_IDENTITY   "Developer ID Application: Name (TEAMID)";
#                            unset -> warn and exit 0 (unsigned build),
#                            unless RIGEXEC_REQUIRE_NOTARIZATION is 1
#   AC_API_KEY_ID, AC_API_ISSUER_ID, AC_API_KEY_PATH
#                            App Store Connect API key; all three set ->
#                            the .app is zipped, notarized, and stapled
#   RIGEXEC_REQUIRE_NOTARIZATION
#                            1 -> missing signing identity or notary
#                            credentials are an error, not a warning.
#                            The release workflow sets this for every
#                            published release, so a release can never
#                            ship unsigned or unnotarized.
#
# Every Mach-O and every nested bundle (.framework, nested .app, .xpc,
# .appex) in the bundle is signed with the hardened runtime, innermost
# first, then the .app itself with the bundle entitlements. Symlinked
# binaries (Python.framework, Qt frameworks) are signed once, at their
# real path. The bundled Python executables also get the entitlements:
# they host usdview, so they need the JIT / library-validation
# allowances, not just the launcher. Any patching (install names,
# rpath, stripping) must happen before this runs: it invalidates
# signatures.
set -euo pipefail

plain_dir=0
if [ "${1:-}" = "--dir" ]; then
    plain_dir=1
    shift
fi
bundle="${1:?usage: sign-macos.sh [--dir] <bundle-dir>}"
entitlements="$(cd "$(dirname "$0")" && pwd)/usdRigView.entitlements"
require="${RIGEXEC_REQUIRE_NOTARIZATION:-0}"

if [ "$plain_dir" = "1" ]; then
    root="$bundle"
else
    root="$bundle/usdRigView.app"
fi

if [ -z "${MACOS_SIGNING_IDENTITY:-}" ]; then
    if [ "$require" = "1" ]; then
        echo "error: MACOS_SIGNING_IDENTITY not set: refusing to" \
            "publish an UNSIGNED bundle" >&2
        exit 1
    fi
    echo "warning: MACOS_SIGNING_IDENTITY not set: bundle stays UNSIGNED" >&2
    exit 0
fi
if [ "$plain_dir" = "1" ]; then
    test -d "$root" || { echo "bundle dir not found: $root" >&2; exit 1; }
else
    test -d "$root" || { echo "no usdRigView.app in $bundle" >&2; exit 1; }
fi

sign_plain() {
    codesign --force --options runtime --timestamp \
        --sign "$MACOS_SIGNING_IDENTITY" "$1"
}
sign_entitled() {
    codesign --force --options runtime --timestamp \
        --entitlements "$entitlements" \
        --sign "$MACOS_SIGNING_IDENTITY" "$1"
}

# Executables that host usdview or rigexec need the entitlements, not just
# the .app launcher: bin/python*, the Python.app host, and the headless
# usdRig launcher dlopen plug-in libraries. The framework Python binary is
# a dylib, not an executable, and must not receive entitlements.
needs_entitlements() {
    case "$1" in
        */app/python/bin/python*) return 0 ;;
        */app/python/Resources/Python.app/Contents/MacOS/Python) return 0 ;;
        */usdRig) return 0 ;;
        *.app) return 0 ;;
        *) return 1 ;;
    esac
}

# Collect every signable, innermost first. Regular Mach-O files and
# symlinks to them (signed once, at the resolved path), plus nested
# bundle directories, which must be signed as bundles to seal their
# resources. Sorting by descending path length signs nested code
# before the bundle that contains it.
{
    root_real="$(python3 -c 'import os,sys; print(os.path.realpath(sys.argv[1]))' "$root")"
    find "$root" \( -type f -o -type l \) | while IFS= read -r file; do
        resolved="$(python3 -c 'import os,sys; print(os.path.realpath(sys.argv[1]))' "$file")"
        if [ -f "$resolved" ] && file -b "$resolved" | grep -q "Mach-O"; then
            case "$resolved" in
                "$root_real"/*) echo "$resolved" ;;
                *) echo "error: Mach-O symlink escapes the bundle:" \
                       "$file -> $resolved" >&2; exit 1 ;;
            esac
        fi
    done
    find "$root_real" -type d \( -name "*.framework" -o -name "*.app" \
        -o -name "*.xpc" -o -name "*.appex" \) | while IFS= read -r dir; do
        if [ "$dir" != "$root_real" ]; then
            echo "$dir"
        fi
    done
} | sort -u | awk '{ print length, $0 }' | sort -rn | cut -d' ' -f2- | \
while IFS= read -r target; do
    if needs_entitlements "$target"; then
        sign_entitled "$target"
    else
        sign_plain "$target"
    fi
done

if [ "$plain_dir" = "0" ]; then
    sign_entitled "$root"
    codesign --verify --deep --strict --verbose=2 "$root"
    # The flattened framework is inferred as a bundle from Resources/Info.plist.
    # Outer --deep verification does not validate its resource envelope here.
    if [ -f "$root/Contents/Resources/app/python/Python" ]; then
        codesign --verify --strict --verbose=2 \
            "$root/Contents/Resources/app/python/Python"
    fi
else
    if [ -f "$root/usdRig" ]; then
        codesign --verify --strict --verbose=2 "$root/usdRig"
    fi
    if [ -f "$root/app/python/Python" ]; then
        codesign --verify --strict --verbose=2 "$root/app/python/Python"
    fi
fi

if [ -n "${AC_API_KEY_ID:-}" ] && [ -n "${AC_API_ISSUER_ID:-}" ] && \
   [ -n "${AC_API_KEY_PATH:-}" ]; then
    notary_dir="$(mktemp -d)"
    trap 'rm -rf "$notary_dir"' EXIT
    zip_file="$notary_dir/notarize.zip"
    result_file="$notary_dir/submission.json"
    ditto -c -k --keepParent "$root" "$zip_file"
    submit_exit=0
    xcrun notarytool submit "$zip_file" \
        --key "$AC_API_KEY_PATH" --key-id "$AC_API_KEY_ID" \
        --issuer "$AC_API_ISSUER_ID" --wait --output-format json \
        > "$result_file" || submit_exit=$?
    cat "$result_file"
    read -r submission_id status < <(python3 - "$result_file" <<'PYNOTARY'
import json
import sys

try:
    with open(sys.argv[1], encoding="utf-8") as stream:
        result = json.load(stream)
    print(result.get("id") or "-", result.get("status") or "-")
except (OSError, ValueError, AttributeError):
    print("- -")
PYNOTARY
    )
    if [ "$submit_exit" != "0" ] || [ "$status" != "Accepted" ]; then
        echo "error: notarization not accepted (status: $status," \
            "submit exit: $submit_exit, submission: $submission_id)" >&2
        if [ "$submission_id" != "-" ]; then
            xcrun notarytool log "$submission_id" \
                --key "$AC_API_KEY_PATH" --key-id "$AC_API_KEY_ID" \
                --issuer "$AC_API_ISSUER_ID" || \
                echo "warning: could not retrieve notarization log" >&2
        fi
        exit 1
    fi
    if [ "$plain_dir" = "0" ]; then
        xcrun stapler staple "$root"
        xcrun stapler validate "$root"
        spctl -a -t exec -vvv "$root"
        echo "notarized and stapled"
    else
        echo "notarized (plain directory; stapling applies to .app only)"
    fi
elif [ "$require" = "1" ]; then
    echo "error: App Store Connect key incomplete: refusing to" \
        "publish a signed but NOT notarized bundle" >&2
    exit 1
else
    echo "warning: App Store Connect key incomplete: signed but NOT notarized" >&2
fi
