# cmake -DSCHEMA=<file.fbs> -P lintFlatBuffersSchema.cmake
#
# A float or double scalar in a table loses -0.0: the builder omits a value
# equal to its default. rigexec.fbs keeps those in F64/F32 structs instead,
# so this refuses any float or double scalar field of a table.
file(READ "${SCHEMA}" _text)
string(REGEX REPLACE "//[^\n]*" "" _text "${_text}")
string(REGEX REPLACE "[\r\n]" " " _text "${_text}")
# A list element cannot hold ";", so field separators become newlines.
string(REPLACE ";" "\n" _text "${_text}")
string(REGEX MATCHALL "(^|[^A-Za-z0-9_])table[ \t]+[A-Za-z_][A-Za-z0-9_]*[^{]*{[^}]*}" _tables "${_text}")
set(_bad "")
foreach(_table IN LISTS _tables)
    string(REGEX REPLACE "^[^A-Za-z0-9_]?table[ \t]*([A-Za-z_][A-Za-z0-9_]*)[^{]*{(.*)}$" "\\1" _name "${_table}")
    string(REGEX REPLACE "^[^A-Za-z0-9_]?table[ \t]*([A-Za-z_][A-Za-z0-9_]*)[^{]*{(.*)}$" "\\2" _body "${_table}")
    string(REGEX MATCHALL "[^\n]+" _fields "${_body}")
    foreach(_field IN LISTS _fields)
        if (_field MATCHES "^[ \t]*([A-Za-z_][A-Za-z0-9_]*)[ \t]*:[ \t]*(float|double|float32|float64)[ \t]*($|=|\\()")
            string(APPEND _bad "  ${_name}.${CMAKE_MATCH_1}\n")
        endif()
    endforeach()
endforeach()
if (_bad)
    message(FATAL_ERROR "float/double scalar fields in ${SCHEMA} tables (use F64/F32):\n${_bad}")
endif()
