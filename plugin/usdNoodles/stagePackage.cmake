# Mirrors the UsdNoodles package from SOURCE_DIR into PACKAGE_DIR, the
# directory whose native/ subdirectory the extension modules are built into,
# so that one directory is the whole importable package.
#
#   cmake -DSOURCE_DIR=<dir> -DPACKAGE_DIR=<dir> -DMATCHING=<spec>
#         -DKEEP=<prefix>[;<prefix>...] -P stagePackage.cmake
#
# MATCHING is the file(COPY) FILES_MATCHING spec that says what the package is
# made of; CMakeLists.txt hands the same spec to its install(), so the staged
# and the installed package cannot disagree. KEEP names the files the build
# itself puts in PACKAGE_DIR -- the extension modules -- which have no source
# counterpart and must survive the pruning below. Each entry is a path
# relative to PACKAGE_DIR without its suffix (native/_noodlesCore keeps
# native/_noodlesCore.so, .pyd, .pdb, ...).
#
# A mirror rather than a copy: a file deleted or renamed in the source is
# deleted here too. A copy would leave the old module importable from the
# build tree, and the tests -- which run against this directory -- would go on
# passing against code that no longer exists.

foreach(_var SOURCE_DIR PACKAGE_DIR MATCHING KEEP)
    if (NOT DEFINED ${_var})
        message(FATAL_ERROR "stagePackage.cmake: ${_var} is not set")
    endif()
endforeach()

file(GLOB_RECURSE _staged RELATIVE "${PACKAGE_DIR}" "${PACKAGE_DIR}/*")
foreach(_file IN LISTS _staged)
    set(_keep FALSE)
    foreach(_prefix IN LISTS KEEP)
        if (_file MATCHES "^${_prefix}\\.")
            set(_keep TRUE)
        endif()
    endforeach()
    if (_keep)
        continue()
    endif()
    # Bytecode of a live module survives (its source exists); bytecode
    # whose module was deleted or renamed is pruned with it, so a
    # retired package cannot linger as an importable namespace. The
    # staged .pyc name never matches the source .py name, so map it
    # back before the existence check.
    set(_source_file "${_file}")
    if (_file MATCHES "__pycache__")
        string(REGEX REPLACE "^(.*)/__pycache__/([^.]+)\\..*\\.pyc$" "\\1/\\2.py" _source_file "${_file}")
        string(REGEX REPLACE "^__pycache__/([^.]+)\\..*\\.pyc$" "\\1.py" _source_file "${_source_file}")
    endif()
    if (NOT EXISTS "${SOURCE_DIR}/${_source_file}")
        file(REMOVE "${PACKAGE_DIR}/${_file}")
    endif()
endforeach()

# Directories whose source counterpart is gone (a retired package such
# as graphview/) go too: an empty directory still binds as a namespace
# package, which is exactly the stale import the mirror exists to deny.
file(GLOB_RECURSE _staged_dirs LIST_DIRECTORIES true RELATIVE "${PACKAGE_DIR}" "${PACKAGE_DIR}/*")
foreach(_dir IN LISTS _staged_dirs)
    if (IS_DIRECTORY "${PACKAGE_DIR}/${_dir}" AND NOT EXISTS "${SOURCE_DIR}/${_dir}")
        file(REMOVE_RECURSE "${PACKAGE_DIR}/${_dir}")
    endif()
endforeach()

# file(COPY) skips a file whose destination has the same timestamp, so an
# unchanged package costs a directory walk, not a rewrite.
file(COPY "${SOURCE_DIR}/" DESTINATION "${PACKAGE_DIR}"
    FILES_MATCHING ${MATCHING})
