// Address text for ovrig/storage.h: native paths and URLs in, the one
// spelling the storage stack routes on out. No SDK type appears here.
#ifndef OVRIG_STORAGE_ADDRESS_H
#define OVRIG_STORAGE_ADDRESS_H

#include "ovrig/abi.h"

#include <string>
#include <string_view>

namespace ovrigStorage {

// Which platform's native paths the text may hold.
enum class PathStyle { Windows, Posix };

PathStyle HostPathStyle();

// ovrig_storage_normalize. `baseDir` must be absolute in `style`.
ovrig_status_t NormalizeAddress(std::string_view address,
                                std::string_view baseDir, PathStyle style,
                                std::string *out, std::string *error);

// The connection a normalised address needs before it routes: the drive
// ("file:///C:/", or "file:///" for a Posix path), the http(s) origin
// ("https://host/") or the Hugging Face repository
// ("hf://datasets/<namespace>/<name>/"). Empty for every other scheme.
std::string RootOf(std::string_view normalized, PathStyle style);

// The Hub's repository type ("model", "dataset", "space") and id
// ("<namespace>/<name>") of a Hugging Face root. False for any other root.
bool HubRepoOf(std::string_view root, std::string *type, std::string *id);

// The scheme of a normalised address, without the colon.
std::string_view SchemeOf(std::string_view normalized);

// The native path of a normalised file address, with '/' separators.
std::string NativePathOf(std::string_view normalized, PathStyle style);

// The last path segment, percent-decoded; a trailing '/' is not a segment,
// nor is a Hugging Face address's revision.
std::string NameOf(std::string_view normalized);

// Percent-encodes one path segment the way the file backend spells it.
std::string EncodeSegment(std::string_view segment);

} // namespace ovrigStorage

#endif // OVRIG_STORAGE_ADDRESS_H
