//! Address text: the one spelling a [`Storage`](crate::Storage) routes on,
//! and the pieces a file browser shows of it.
//!
//! A normalised address is a URL. A local file is `file:///C:/dir/a.usda`
//! (`file:///dir/a.usda` off Windows) with every byte outside
//! `A-Z a-z 0-9 - _ . ~ / :` percent-encoded, as `ovrig_storage_normalize`
//! writes it; a directory ends in `/`.

use ovrig_types::{Error, Result, Status};

fn invalid(message: impl Into<String>) -> Error {
    Error::new(Status::InvalidArgument, message)
}

fn unreserved(byte: u8) -> bool {
    byte.is_ascii_alphanumeric() || matches!(byte, b'-' | b'_' | b'.' | b'~' | b'/' | b':')
}

/// Percent-encodes path text the way the file backend spells it.
pub fn encode(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    for byte in text.bytes() {
        if unreserved(byte) {
            out.push(byte as char);
        } else {
            out.push_str(&format!("%{byte:02X}"));
        }
    }
    out
}

/// Undoes [`encode`]. A `%` that starts no escape stays.
pub fn decode(text: &str) -> String {
    let bytes = text.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        let hex = |b: u8| (b as char).to_digit(16);
        if bytes[i] == b'%' && i + 2 < bytes.len() {
            if let (Some(hi), Some(lo)) = (hex(bytes[i + 1]), hex(bytes[i + 2])) {
                out.push((hi * 16 + lo) as u8);
                i += 3;
                continue;
            }
        }
        out.push(bytes[i]);
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

/// The scheme of a URL, lower-cased: the text before `://`. A drive letter
/// is not one.
pub fn scheme(address: &str) -> Option<String> {
    let (lead, _) = address.split_once("://")?;
    let named = lead.len() >= 2
        && lead.starts_with(|c: char| c.is_ascii_alphabetic())
        && lead
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || matches!(c, '+' | '.' | '-'));
    named.then(|| lead.to_ascii_lowercase())
}

/// Whether a normalised address is a file on this machine.
pub fn is_local(address: &str) -> bool {
    address.starts_with("file:///")
}

/// [`normalize`] for one platform's native paths.
pub fn normalize_as(address: &str, base_dir: &str, windows: bool) -> Result<String> {
    if address.is_empty() || address.contains('\0') {
        return Err(invalid("an address is empty or holds a NUL"));
    }
    let path = match scheme(address) {
        Some(scheme) if scheme != "file" => {
            let rest = &address[scheme.len() + 3..];
            let (authority, path) = match rest.find(['/', '?', '#']) {
                Some(at) => rest.split_at(at),
                None => (rest, ""),
            };
            if authority.is_empty() {
                return Err(invalid(format!("{address} names no host")));
            }
            let authority = if scheme == "http" || scheme == "https" {
                // The host is case-blind; what a user wrote before it is not.
                match authority.rsplit_once('@') {
                    Some((user, host)) => format!("{user}@{}", host.to_ascii_lowercase()),
                    None => authority.to_ascii_lowercase(),
                }
            } else {
                authority.to_string()
            };
            let path = if path.starts_with('/') {
                path.to_string()
            } else {
                format!("/{path}")
            };
            return Ok(format!("{scheme}://{authority}{path}"));
        }
        Some(_) => {
            let rest = &address["file://".len()..];
            let rest = rest.split('#').next().unwrap_or("");
            let rest = match rest.strip_prefix("localhost") {
                Some(local) if local.starts_with('/') => local,
                _ => rest,
            };
            if !rest.starts_with('/') {
                return Err(Error::new(
                    Status::Unavailable,
                    format!("{address}: a file on another machine is not served"),
                ));
            }
            let decoded = decode(rest).replace('\\', "/");
            if windows {
                let path = decoded[1..].to_string();
                let bytes = path.as_bytes();
                if !(bytes.len() >= 2 && bytes[0].is_ascii_alphabetic() && bytes[1] == b':') {
                    return Err(Error::new(
                        Status::Unavailable,
                        format!("{address}: network shares are not served"),
                    ));
                }
                path
            } else {
                decoded
            }
        }
        None => address.replace('\\', "/"),
    };
    let unc = || {
        Error::new(
            Status::Unavailable,
            format!("{address}: network shares are not served"),
        )
    };
    let path = if windows {
        match path.strip_prefix("//?/") {
            Some(long) if long.to_ascii_uppercase().starts_with("UNC/") => return Err(unc()),
            Some(long) => long.to_string(),
            None => path,
        }
    } else {
        path
    };
    if windows && path.starts_with("//") {
        return Err(unc());
    }
    let drive = |text: &str| {
        let bytes = text.as_bytes();
        bytes.len() >= 2 && bytes[0].is_ascii_alphabetic() && bytes[1] == b':'
    };
    let absolute = |text: &str| {
        if windows {
            drive(text) && (text.len() == 2 || text.as_bytes()[2] == b'/')
        } else {
            text.starts_with('/')
        }
    };
    let whole = if absolute(&path) {
        path
    } else {
        let base = if base_dir.is_empty() {
            std::env::current_dir()
                .map_err(|e| invalid(format!("no working directory: {e}")))?
                .to_string_lossy()
                .into_owned()
        } else {
            base_dir.to_string()
        }
        .replace('\\', "/");
        if !absolute(&base) {
            return Err(invalid(format!("the base {base_dir} is not absolute")));
        }
        format!("{}/{path}", base.trim_end_matches('/'))
    };
    let directory = whole.ends_with('/');
    let (root, rest) = if windows {
        (whole[..2].to_ascii_uppercase(), &whole[2..])
    } else {
        (String::new(), whole.as_str())
    };
    let mut parts: Vec<&str> = Vec::new();
    for part in rest.split('/') {
        match part {
            "" | "." => {}
            ".." => {
                parts.pop();
            }
            part => parts.push(part),
        }
    }
    let mut out = format!("file:///{root}");
    if windows {
        out.push('/');
    }
    out.push_str(&encode(&parts.join("/")));
    if directory && !parts.is_empty() {
        out.push('/');
    }
    Ok(out)
}

/// The one spelling of an address. A native path, absolute or relative to
/// `base_dir` (the working directory when that is empty), becomes a file
/// URL with `.`, `..` and doubled separators resolved; a file URL is
/// rewritten the same way; any other URL keeps its text, with the scheme
/// and an http(s) host in lower case. A trailing separator is kept: it
/// names a directory. Network shares are refused as unavailable.
pub fn normalize(address: &str, base_dir: &str) -> Result<String> {
    normalize_as(address, base_dir, cfg!(windows))
}

/// The native path of a normalised file address, with `/` separators.
/// `None` for any other address.
pub fn local_path(address: &str) -> Option<String> {
    let rest = address.strip_prefix("file://")?;
    let decoded = decode(rest);
    let bytes = decoded.as_bytes();
    // "/C:/dir" is a Windows path behind a URL's leading slash.
    if bytes.len() >= 3 && bytes[0] == b'/' && bytes[1].is_ascii_alphabetic() && bytes[2] == b':' {
        return Some(decoded[1..].to_string());
    }
    Some(decoded)
}

/// How an address reads to a person: the native path of a local file, the
/// URL of anything else.
pub fn display(address: &str) -> String {
    local_path(address).unwrap_or_else(|| address.to_string())
}

/// Where the path of a normalised address starts: after `file:///C:` or
/// the authority.
fn path_start(address: &str) -> usize {
    let Some(at) = address.find("://") else {
        return 0;
    };
    let rest = &address[at + 3..];
    if address.starts_with("file:///") {
        let bytes = rest.as_bytes();
        let drive = bytes.len() >= 3 && bytes[1].is_ascii_alphabetic() && bytes[2] == b':';
        return at + 3 + if drive { 3 } else { 0 };
    }
    at + 3 + rest.find('/').unwrap_or(rest.len())
}

/// The address of `name` inside a directory.
pub fn join(directory: &str, name: &str, is_directory: bool) -> String {
    let mut out = directory.to_string();
    if !out.ends_with('/') {
        out.push('/');
    }
    out.push_str(&encode(name).replace('/', "%2F"));
    if is_directory {
        out.push('/');
    }
    out
}

/// The directory an address is in, or `None` at a root.
pub fn parent(address: &str) -> Option<String> {
    let start = path_start(address);
    let path = address[start..].trim_end_matches('/');
    let cut = path.rfind('/')?;
    Some(format!("{}{}/", &address[..start], &path[..cut]))
}

/// The root an address is under: its drive (`file:///C:/`), `file:///`, or
/// the URL's origin.
pub fn root(address: &str) -> String {
    format!("{}/", &address[..path_start(address)])
}

/// The last path segment, decoded; the root's own name at a root.
pub fn name(address: &str) -> String {
    let start = path_start(address);
    let path = address[start..].trim_end_matches('/');
    match path.rsplit_once('/') {
        Some((_, last)) if !last.is_empty() => decode(last),
        _ => root_name(address),
    }
}

fn root_name(address: &str) -> String {
    let root = root(address);
    match root.strip_prefix("file:///") {
        Some("") => "/".to_string(),
        Some(drive) => drive.trim_end_matches('/').to_string(),
        None => {
            let host = root.split("://").nth(1).unwrap_or(&root);
            host.trim_end_matches('/').to_string()
        }
    }
}

/// The directories from the root down to an address, each with its name
/// and its own address: a breadcrumb trail.
pub fn crumbs(address: &str) -> Vec<(String, String)> {
    let start = path_start(address);
    let mut at = root(address);
    let mut out = vec![(root_name(address), at.clone())];
    let path = &address[start..];
    let directory = path.ends_with('/');
    let parts: Vec<&str> = path.split('/').filter(|p| !p.is_empty()).collect();
    for (i, part) in parts.iter().enumerate() {
        at.push_str(part);
        if i + 1 < parts.len() || directory {
            at.push('/');
        }
        out.push((decode(part), at.clone()));
    }
    out
}

/// Whether a file name is a USD layer's: `.usd`, `.usda`, `.usdc`, `.usdz`.
pub fn is_usd(name: &str) -> bool {
    extension(name).is_some_and(|e| matches!(e.as_str(), "usd" | "usda" | "usdc" | "usdz"))
}

/// A file name's extension, lower-cased, without the dot.
pub fn extension(name: &str) -> Option<String> {
    let name = name.split(['?', '#']).next().unwrap_or(name);
    let (stem, extension) = name.rsplit_once('.')?;
    (!stem.is_empty() && !extension.is_empty() && !extension.contains('/'))
        .then(|| extension.to_ascii_lowercase())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn win(address: &str) -> String {
        normalize_as(address, "C:\\base dir", true).unwrap()
    }

    fn posix(address: &str) -> String {
        normalize_as(address, "/base dir", false).unwrap()
    }

    #[test]
    fn a_native_path_becomes_a_file_url_as_the_library_spells_it() {
        assert_eq!(win("d:\\x\\y.usda"), "file:///D:/x/y.usda");
        assert_eq!(win("D:/a/./b/../c//d.usd"), "file:///D:/a/c/d.usd");
        assert_eq!(
            win("C:\\my dir\\caf\u{e9}.usd"),
            "file:///C:/my%20dir/caf%C3%A9.usd"
        );
        assert_eq!(win("C:"), "file:///C:/");
        assert_eq!(win("C:\\dir\\"), "file:///C:/dir/");
        assert_eq!(win("rel\\f.usda"), "file:///C:/base%20dir/rel/f.usda");
        assert_eq!(win("..\\f.usda"), "file:///C:/f.usda");
        assert_eq!(win("\\\\?\\D:\\x.usda"), "file:///D:/x.usda");
        assert_eq!(
            win("file://localhost/C:/my%20dir/a%20b.usd"),
            "file:///C:/my%20dir/a%20b.usd"
        );
        assert_eq!(win("file:///C:/a/../b/./c/"), "file:///C:/b/c/");
        assert_eq!(win("file:///C:/100%.usd"), "file:///C:/100%25.usd");
        assert_eq!(win("file:///C:/a%5Cb.usd"), "file:///C:/a/b.usd");
        assert_eq!(win("file:///C:/a.usd#frag"), "file:///C:/a.usd");
        assert_eq!(posix("/x/y.usda"), "file:///x/y.usda");
        assert_eq!(posix("/dir/"), "file:///dir/");
        assert_eq!(posix("/"), "file:///");
        assert_eq!(posix("rel/f.usda"), "file:///base%20dir/rel/f.usda");
        assert_eq!(posix("file://localhost/x/../y"), "file:///y");
    }

    #[test]
    fn other_urls_keep_their_text_and_shares_are_refused() {
        assert_eq!(
            win("HTTPS://Raw.GitHubUserContent.com/A/B.md?x=Y#f"),
            "https://raw.githubusercontent.com/A/B.md?x=Y#f"
        );
        assert_eq!(win("https://Host"), "https://host/");
        assert_eq!(
            win("https://User:Pw@Host:8443/a b"),
            "https://User:Pw@host:8443/a b"
        );
        assert_eq!(win("S3://Bucket/Key.usd"), "s3://Bucket/Key.usd");
        assert_eq!(win("gs://bucket"), "gs://bucket/");
        let status = |address: &str, windows: bool| {
            normalize_as(address, if windows { "C:/b" } else { "/b" }, windows)
                .unwrap_err()
                .status
        };
        for share in [
            "\\\\server\\share\\x.usda",
            "//server/share/x.usda",
            "\\\\?\\UNC\\server\\share\\x.usda",
            "file://server/share/x.usda",
            "file:////server/share/x.usda",
        ] {
            assert_eq!(status(share, true), Status::Unavailable, "{share}");
        }
        assert_eq!(
            status("file://server/share/x.usda", false),
            Status::Unavailable
        );
        assert_eq!(status("", true), Status::InvalidArgument);
        assert_eq!(status("a\0b", true), Status::InvalidArgument);
        assert_eq!(status("https:///nohost", true), Status::InvalidArgument);
        assert!(normalize_as("rel.usda", "not/absolute", true).is_err());
    }

    #[test]
    fn an_address_gives_its_path_its_name_its_parent_and_its_crumbs() {
        let file = "file:///C:/my%20dir/sub/a%20b.usda";
        assert_eq!(local_path(file).unwrap(), "C:/my dir/sub/a b.usda");
        assert_eq!(local_path("file:///x/y%20z").unwrap(), "/x/y z");
        assert_eq!(local_path("https://host/a"), None);
        assert_eq!(display("https://host/a"), "https://host/a");
        assert_eq!(name(file), "a b.usda");
        assert_eq!(name("file:///C:/my%20dir/"), "my dir");
        assert_eq!(name("file:///C:/"), "C:");
        assert_eq!(name("https://host/"), "host");
        assert_eq!(parent(file).unwrap(), "file:///C:/my%20dir/sub/");
        assert_eq!(parent("file:///C:/my%20dir/").unwrap(), "file:///C:/");
        assert_eq!(parent("file:///C:/"), None);
        assert_eq!(parent("file:///x/").unwrap(), "file:///");
        assert_eq!(parent("file:///"), None);
        assert_eq!(parent("https://host/a/b.usd").unwrap(), "https://host/a/");
        assert_eq!(parent("https://host/"), None);
        assert_eq!(root(file), "file:///C:/");
        assert_eq!(root("https://host/a/b"), "https://host/");
        assert_eq!(
            crumbs("file:///C:/my%20dir/sub/"),
            [
                ("C:".to_string(), "file:///C:/".to_string()),
                ("my dir".to_string(), "file:///C:/my%20dir/".to_string()),
                ("sub".to_string(), "file:///C:/my%20dir/sub/".to_string()),
            ]
        );
        assert_eq!(crumbs("file:///a/")[0], ("/".into(), "file:///".into()));
        assert_eq!(
            join("file:///C:/my%20dir/", "a b.usda", false),
            "file:///C:/my%20dir/a%20b.usda"
        );
        assert_eq!(join("file:///C:/d", "sub", true), "file:///C:/d/sub/");
    }

    #[test]
    fn usd_files_are_told_by_their_extension() {
        for name in ["a.usd", "A.USDA", "b.usdc", "c.usdz", "x.usda?raw=1"] {
            assert!(is_usd(name), "{name}");
        }
        for name in ["a.txt", "usda", ".usda", "a.usdx", "dir.usd/file"] {
            assert!(!is_usd(name), "{name}");
        }
    }
}
