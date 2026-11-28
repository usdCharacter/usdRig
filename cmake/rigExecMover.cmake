include_guard(GLOBAL)
include(CMakeParseArguments)

# A built-in mover's USD adapter and its authoritative schema: the adapter
# binds and validates the mover, and its op binder (rigExecScene/
# externalOps.cpp) runs it on an op. A plugin mover ships its adapter in its
# op plugin instead: rigexec_add_op_plugin(... USD_ADAPTER ... FACTORY ...).
function(rigexec_add_mover name)
    cmake_parse_arguments(M "BUILTIN"
        "USD_ADAPTER;FACTORY;SCHEMA;SCHEMA_TYPE"
        "SCHEMA_DEPENDS;SCHEMA_READS" ${ARGN})
    if(M_UNPARSED_ARGUMENTS OR M_KEYWORDS_MISSING_VALUES OR NOT M_BUILTIN)
        message(FATAL_ERROR "Invalid rigexec_add_mover(${name}) arguments: a plugin mover's adapter belongs in rigexec_add_op_plugin")
    endif()
    foreach(_required USD_ADAPTER FACTORY SCHEMA SCHEMA_TYPE)
        if(NOT M_${_required})
            message(FATAL_ERROR "rigexec_add_mover(${name}) requires ${_required}")
        endif()
    endforeach()
    if(NOT name MATCHES "^[A-Za-z_][A-Za-z0-9_]*$")
        message(FATAL_ERROR "Mover module names must be C++ identifiers")
    endif()
    get_property(_schema_types GLOBAL PROPERTY RIGEXEC_MODULE_SCHEMA_TYPES)
    if(M_SCHEMA_TYPE IN_LIST _schema_types)
        message(FATAL_ERROR "Mover schema already registered: ${M_SCHEMA_TYPE}")
    endif()
    set_property(GLOBAL APPEND PROPERTY RIGEXEC_MODULE_SCHEMA_TYPES "${M_SCHEMA_TYPE}")
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    if(DEFINED USD_INSTALL_DIR)
        set(_usd "${USD_INSTALL_DIR}")
    else()
        set(_usd "${rigExec_USD_INSTALL_DIR}")
    endif()
    get_filename_component(_schema "${M_SCHEMA}" ABSOLUTE BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
    set(_generated "${CMAKE_CURRENT_BINARY_DIR}/${name}-generated")
    file(MAKE_DIRECTORY "${_generated}")
    set(_schema_header "${_generated}/${name}Schema.h")
    set(_adapter "${_generated}/${name}Registration.cpp")
    file(CONFIGURE OUTPUT "${_adapter}" CONTENT
        "// Generated USD adapter registration.\n#include \"rigExec/api/moverRegistry.h\"\n#include \"${name}Schema.h\"\nnamespace rigExec {\nRigExecMoverHandler ${M_FACTORY}(std::string_view schemaType);\nnamespace {\nconst bool registered = RigExecRegisterMoverHandler(${M_FACTORY}(${name}Schema::Type));\n}\n}\n")
    set(_schema_args)
    foreach(_read IN LISTS M_SCHEMA_READS)
        list(APPEND _schema_args --read-type "${_read}")
    endforeach()
    if(NOT TARGET rigExec)
        message(FATAL_ERROR "BUILTIN movers require the RigExec build targets")
    endif()
    target_sources(rigExec PRIVATE "${M_USD_ADAPTER}" "${_adapter}")
    target_include_directories(rigExec PRIVATE "${_generated}")
    add_custom_command(OUTPUT "${_schema_header}"
        COMMAND "${Python3_EXECUTABLE}" -S "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/generateMoverSchema.py"
            --usd "${_usd}" --schema "${_schema}" --type "${M_SCHEMA_TYPE}"
            --namespace "${name}Schema" --header "${_schema_header}" ${_schema_args}
        DEPENDS "${_schema}" ${M_SCHEMA_DEPENDS} "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/generateMoverSchema.py"
        VERBATIM)
    add_custom_target(${name}Schema DEPENDS "${_schema_header}")
    add_dependencies(rigExec ${name}Schema)
endfunction()
