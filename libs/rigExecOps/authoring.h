#ifndef RIGEXEC_OPS_AUTHORING_H
#define RIGEXEC_OPS_AUTHORING_H

/// Builders for the schema property an op's port or payload field is
/// authored with (RigExecPropertyInfo).

#include "rigExec/api/registry.h"

#include <cstddef>

namespace rigExecOps::authoring {

/// The base of a schema class that inherits no RigExec class.
inline constexpr const char *kTyped = "Typed";

/// The extraPlugInfo key naming a class's node-graph icon.
inline constexpr const char *kNodeGraphIcon = "nodeGraphIcon";

inline constexpr const char *kRealAuthored = "double";
inline constexpr const char *kMat4rAuthored = "matrix4d";

/// An op whose class schema.usda keeps by hand: the properties it declares
/// are checked against that class, which stays their source.
inline constexpr rigExec::RigExecSchemaInfo
HandAuthored(const char *className)
{
    return {className, nullptr, nullptr,
            rigExec::RigExecSchemaMode::HandAuthored};
}

inline rigExec::RigExecPropertyInfo
Property(const char *schemaName, const void *fallback,
         const char *doc = nullptr, bool uniform = false)
{
    rigExec::RigExecPropertyInfo info;
    info.schemaName = schemaName;
    info.fallback = fallback;
    info.doc = doc;
    info.uniform = uniform;
    return info;
}

inline rigExec::RigExecPropertyInfo
Uniform(const char *schemaName, const void *fallback, const char *doc = nullptr)
{
    return Property(schemaName, fallback, doc, true);
}

/// A uniform token property; entry i of \p tokens is the token of value i.
template <size_t N>
rigExec::RigExecPropertyInfo
Tokens(const char *schemaName, const void *fallback,
       const char *const (&tokens)[N], const char *doc = nullptr)
{
    rigExec::RigExecPropertyInfo info = Uniform(schemaName, fallback, doc);
    info.tokens = tokens;
    info.tokenCount = N;
    return info;
}

inline rigExec::RigExecPropertyInfo
Relationship(const char *schemaName, const char *doc = nullptr,
             rigExec::RigExecPropertyBinding binding =
                 rigExec::RigExecPropertyBinding::Connection)
{
    rigExec::RigExecPropertyInfo info = Property(schemaName, nullptr, doc);
    info.binding = binding;
    return info;
}

/// A port or field whose value is made of \p components, one per column.
template <size_t N>
rigExec::RigExecPropertyInfo
Components(const rigExec::RigExecPropertyInfo (&components)[N])
{
    rigExec::RigExecPropertyInfo info;
    info.components = components;
    info.componentCount = N;
    return info;
}

/// A Fixed payload field of \p width values authored as one tuple
/// property of \p authoredType; \p fallback points to \p width values.
inline rigExec::RigExecPropertyInfo
Tuple(const char *schemaName, const void *fallback, const char *authoredType,
      uint32_t width, const char *doc = nullptr)
{
    rigExec::RigExecPropertyInfo info = Property(schemaName, fallback, doc);
    info.authoredType = authoredType;
    info.tupleWidth = width;
    return info;
}

inline rigExec::RigExecPropertyInfo
WithRole(rigExec::RigExecPropertyInfo info, rigExec::RigExecPropertyRole role)
{
    info.role = role;
    return info;
}

inline rigExec::RigExecPropertyInfo
WithType(rigExec::RigExecPropertyInfo info, const char *authoredType)
{
    info.authoredType = authoredType;
    return info;
}

inline rigExec::RigExecPortDesc
Authored(rigExec::RigExecPortDesc port,
         const rigExec::RigExecPropertyInfo &info)
{
    port.authoring = &info;
    return port;
}

inline rigExec::RigExecFieldDesc
Authored(rigExec::RigExecFieldDesc field,
         const rigExec::RigExecPropertyInfo &info)
{
    field.authoring = &info;
    return field;
}

} // namespace rigExecOps::authoring

#endif
