function(rigexec_embed_text input output symbol)
    file(READ "${input}" _text)
    string(LENGTH "${_text}" _length)
    set(_out "#pragma once\ninline constexpr const char ${symbol}[] =\n")
    set(_at 0)
    while (_at LESS _length)
        string(SUBSTRING "${_text}" ${_at} 4000 _chunk)
        string(APPEND _out "R\"RXTEXT(${_chunk})RXTEXT\"\n")
        math(EXPR _at "${_at} + 4000")
    endwhile()
    string(APPEND _out ";\n")
    file(WRITE "${output}.tmp" "${_out}")
    file(COPY_FILE "${output}.tmp" "${output}" ONLY_IF_DIFFERENT)
    file(REMOVE "${output}.tmp")
    set_property(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}" APPEND PROPERTY
        CMAKE_CONFIGURE_DEPENDS "${input}")
endfunction()

function(rigexec_compile_spirv output source)
    cmake_parse_arguments(_spv "" "" "DEFINES;DEPENDS" ${ARGN})
    set(_flags)
    foreach (_define IN LISTS _spv_DEFINES)
        list(APPEND _flags "-D${_define}")
    endforeach()
    get_filename_component(_dir "${source}" DIRECTORY)
    add_custom_command(
        OUTPUT "${output}"
        COMMAND Vulkan::glslc --target-env=vulkan1.0 -fshader-stage=compute
                -mfmt=num ${_flags} -I "${_dir}" -o "${output}" "${source}"
        DEPENDS "${source}" ${_spv_DEPENDS}
        VERBATIM)
endfunction()
