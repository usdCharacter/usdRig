//! Storage: where files live, behind one trait.
//!
//! The File menu opens, saves and browses through [`Storage`], so a tool
//! does not care whether an address is a path on a drive or a URL. Every
//! operation is a request: it returns a [`Ticket`] at once and the caller
//! asks [`Storage::poll`] once a frame until it is no longer pending.
//! Nothing here waits.
//!
//! There are two implementations. `NativeStorage` (feature `native`)
//! is `ovrigStorage`, built on the ovstorage SDK: local drives, http(s) and
//! the object stores whose plugins load. [`FsStorage`] is plain `std::fs`:
//! local files only, used when the library was built without the SDK or
//! cannot start, and by tests. [`open`] picks.

use ovrig_types::{Error, Result, Status};
use std::collections::HashMap;
use std::path::{Path, PathBuf};

pub mod address;
#[cfg(feature = "native")]
mod native;
#[cfg(feature = "native")]
pub use native::NativeStorage;

/// What a backend reports about one object.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Info {
    /// The normalised address.
    pub address: String,
    /// Whether anything is there.
    pub exists: bool,
    /// Whether it is a directory.
    pub is_directory: bool,
    /// Its size in bytes, when known.
    pub size: Option<u64>,
    /// When it was last written, in nanoseconds since 1970, when known.
    pub modified: Option<u64>,
    /// A token that changes when the bytes do; empty when the backend has
    /// none.
    pub etag: String,
    /// Whether a put there can succeed.
    pub writable: bool,
}

/// One child of a listed directory.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Entry {
    /// The last path segment, decoded.
    pub name: String,
    /// The normalised address; a directory's ends in `/`.
    pub address: String,
    /// Whether it is a directory.
    pub is_directory: bool,
    /// Its size in bytes, when known.
    pub size: Option<u64>,
    /// When it was last written, in nanoseconds since 1970, when known.
    pub modified: Option<u64>,
}

/// A place a file browser starts from.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Root {
    /// `C:`, a host, or a connection's name.
    pub name: String,
    /// The address to list.
    pub address: String,
    /// `file`, `http`, `s3`...
    pub backend: String,
    /// On this machine.
    pub local: bool,
    /// Accepts puts.
    pub writable: bool,
    /// Can be listed.
    pub listable: bool,
    /// Addressable, but not offered as a place to browse.
    pub hidden: bool,
}

/// Why a request failed.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Detail {
    /// Nothing finer than the message.
    #[default]
    Other,
    /// Nothing is at the address.
    NotFound,
    /// A put with `no_overwrite` found something there.
    AlreadyExists,
    /// A put's `if_match_etag` is stale.
    PreconditionFailed,
    /// The backend refused.
    PermissionDenied,
    /// The backend has no such operation.
    Unsupported,
    /// No backend serves the address.
    NoRoute,
    /// The request was cancelled.
    Cancelled,
    /// The address cannot be read as one.
    InvalidAddress,
    /// Worth another try.
    Transient,
    /// The backend wants credentials.
    AuthRequired,
    /// A put could not read its local file.
    LocalIo,
    /// The storage was closed first.
    ShutDown,
}

/// A failed request.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Failure {
    /// Why, as a kind.
    pub detail: Detail,
    /// Why, in words.
    pub message: String,
}

impl Failure {
    /// A failure of `detail` with a message.
    pub fn new(detail: Detail, message: impl Into<String>) -> Failure {
        Failure {
            detail,
            message: message.into(),
        }
    }
}

/// What a finished request answers.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Reply {
    /// `stat` and `put`: the object as it now is.
    Info(Info),
    /// `list`: the directory's children, directories first, then by name
    /// without regard to case.
    Entries(Vec<Entry>),
    /// `fetch`: a local file holding the object's bytes, and the object as
    /// it was when fetched. The file of a remote object is the cache's and
    /// stays only until the ticket is released.
    Fetched {
        /// The local file.
        path: String,
        /// The object at fetch time.
        info: Info,
    },
    /// `roots`.
    Roots(Vec<Root>),
}

/// Where a request stands.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Poll {
    /// Still running.
    Pending,
    /// Finished.
    Done(Reply),
    /// Failed.
    Failed(Failure),
}

/// A request in flight or finished, until it is released.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Ticket(pub u64);

/// Files and directories by address. One owner; no call waits.
pub trait Storage {
    /// Which implementation this is, for the status line: `ovstorage` or
    /// `files`.
    fn name(&self) -> &'static str;
    /// The one spelling of an address: a native path (relative ones against
    /// `base_dir`, or the working directory when that is empty) becomes a
    /// `file:///` URL; other URLs keep their text.
    fn normalize(&self, address: &str, base_dir: &str) -> Result<String>;
    /// Asks what is at an address. Nothing there is a success.
    fn stat(&mut self, address: &str) -> Result<Ticket>;
    /// Asks for a directory's children.
    fn list(&mut self, address: &str) -> Result<Ticket>;
    /// Asks for a local file holding the object's bytes.
    fn fetch(&mut self, address: &str) -> Result<Ticket>;
    /// Stores the bytes of `local_path` at an address. A non-empty
    /// `if_match_etag` fails the write unless the destination carries that
    /// etag; `no_overwrite` fails it when anything is there.
    fn put(
        &mut self,
        address: &str,
        local_path: &str,
        if_match_etag: &str,
        no_overwrite: bool,
    ) -> Result<Ticket>;
    /// Asks where a file browser starts.
    fn roots(&mut self) -> Result<Ticket>;
    /// Where a request stands. A released or unknown ticket has failed.
    fn poll(&mut self, ticket: Ticket) -> Poll;
    /// Asks a pending request to stop.
    fn cancel(&mut self, ticket: Ticket);
    /// Gives a request up. A fetched cache file may go with it.
    fn release(&mut self, ticket: Ticket);
}

/// Where the storage keeps what it downloads and its bookkeeping.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Dirs {
    /// Remote objects are materialised here.
    pub cache: PathBuf,
    /// The cache's bookkeeping, and files on their way to a put.
    pub state: PathBuf,
}

impl Dirs {
    /// The per-user directories: under `%LOCALAPPDATA%\ovRig` on Windows,
    /// `~/Library/Caches/ovRig` on macOS, `$XDG_CACHE_HOME/ovrig` or
    /// `~/.cache/ovrig` elsewhere, and the system's temporary directory
    /// when none of those is set.
    pub fn user() -> Dirs {
        let var = |name: &str| std::env::var_os(name).filter(|v| !v.is_empty());
        let base = if cfg!(windows) {
            var("LOCALAPPDATA").map(|d| PathBuf::from(d).join("ovRig"))
        } else if cfg!(target_os = "macos") {
            var("HOME").map(|d| PathBuf::from(d).join("Library/Caches/ovRig"))
        } else {
            var("XDG_CACHE_HOME")
                .map(PathBuf::from)
                .or_else(|| var("HOME").map(|d| PathBuf::from(d).join(".cache")))
                .map(|d| d.join("ovrig"))
        }
        .unwrap_or_else(|| std::env::temp_dir().join("ovRig"));
        Dirs::under(&base.join("storage"))
    }

    /// `cache` and `state` under one directory.
    pub fn under(base: &Path) -> Dirs {
        Dirs {
            cache: base.join("cache"),
            state: base.join("state"),
        }
    }
}

/// Opens the storage: `ovrigStorage` when the build has it and it starts,
/// else plain files, with why. Loading the SDK's plugins takes about a
/// second, so call this away from the thread that draws.
pub fn open(dirs: &Dirs) -> (Box<dyn Storage + Send>, Option<String>) {
    #[cfg(feature = "native")]
    {
        match NativeStorage::create(dirs) {
            Ok(storage) => (Box::new(storage), None),
            Err(error) => (
                Box::new(FsStorage::new()),
                Some(format!("local files only: {}", error.message)),
            ),
        }
    }
    #[cfg(not(feature = "native"))]
    {
        let _ = dirs;
        (Box::new(FsStorage::new()), None)
    }
}

/// One request's work, as plain data a thread can take.
#[derive(Clone, Debug)]
enum Work {
    Stat(String),
    List(String),
    Fetch(String),
    Put {
        address: String,
        local: String,
        if_match: String,
        no_overwrite: bool,
    },
    Roots,
}

type Outcome = std::result::Result<Reply, Failure>;

enum Slot {
    Running(std::thread::JoinHandle<Outcome>),
    Done(Outcome),
}

/// Local files through `std::fs`. Each request runs on a thread of its own
/// and is collected by [`Storage::poll`] once it has finished, so a slow
/// drive holds no frame up; [`FsStorage::inline`] does the work at the call
/// instead, which is what tests want.
pub struct FsStorage {
    inline: bool,
    next: u64,
    slots: HashMap<u64, Slot>,
}

impl Default for FsStorage {
    fn default() -> FsStorage {
        FsStorage::new()
    }
}

impl FsStorage {
    /// A storage whose requests run on threads.
    pub fn new() -> FsStorage {
        FsStorage {
            inline: false,
            next: 1,
            slots: HashMap::new(),
        }
    }

    /// A storage whose requests are finished when the call returns.
    pub fn inline() -> FsStorage {
        FsStorage {
            inline: true,
            ..FsStorage::new()
        }
    }

    fn start(&mut self, work: Work) -> Result<Ticket> {
        let id = self.next;
        self.next += 1;
        let slot = if self.inline {
            Slot::Done(run(work))
        } else {
            let handle = std::thread::Builder::new()
                .name("ovrig-files".into())
                .spawn(move || run(work))
                .map_err(|e| Error::new(Status::Error, format!("no thread for a request: {e}")))?;
            Slot::Running(handle)
        };
        self.slots.insert(id, slot);
        Ok(Ticket(id))
    }
}

fn failure(detail: Detail, what: &str, error: &std::io::Error) -> Failure {
    let detail = match error.kind() {
        std::io::ErrorKind::NotFound => Detail::NotFound,
        std::io::ErrorKind::PermissionDenied => Detail::PermissionDenied,
        _ => detail,
    };
    Failure::new(detail, format!("{what}: {error}"))
}

fn native(address: &str) -> std::result::Result<PathBuf, Failure> {
    address::local_path(address)
        .map(PathBuf::from)
        .ok_or_else(|| {
            Failure::new(
                Detail::NoRoute,
                format!("{address} is not a local file: this build reads local files only"),
            )
        })
}

fn nanos(time: std::io::Result<std::time::SystemTime>) -> Option<u64> {
    let since = time.ok()?.duration_since(std::time::UNIX_EPOCH).ok()?;
    u64::try_from(since.as_nanos()).ok()
}

fn info_of(address: &str, path: &Path) -> Info {
    match std::fs::metadata(path) {
        Ok(meta) => {
            let modified = nanos(meta.modified());
            Info {
                address: address.to_string(),
                exists: true,
                is_directory: meta.is_dir(),
                size: (!meta.is_dir()).then_some(meta.len()),
                modified,
                etag: if meta.is_dir() {
                    String::new()
                } else {
                    format!("{:x}-{:x}", modified.unwrap_or(0), meta.len())
                },
                writable: !meta.permissions().readonly(),
            }
        }
        Err(_) => Info {
            address: address.to_string(),
            writable: true,
            ..Info::default()
        },
    }
}

fn run(work: Work) -> Outcome {
    match work {
        Work::Stat(address) => Ok(Reply::Info(info_of(&address, &native(&address)?))),
        Work::List(address) => {
            let path = native(&address)?;
            let read = std::fs::read_dir(&path)
                .map_err(|e| failure(Detail::Other, &path.display().to_string(), &e))?;
            let mut entries = Vec::new();
            for entry in read.flatten() {
                let name = entry.file_name().to_string_lossy().into_owned();
                // An entry nobody may stat is left out, as the library does.
                let Ok(meta) = entry.metadata() else {
                    continue;
                };
                entries.push(Entry {
                    address: address::join(&address, &name, meta.is_dir()),
                    name,
                    is_directory: meta.is_dir(),
                    size: (!meta.is_dir()).then_some(meta.len()),
                    modified: nanos(meta.modified()),
                });
            }
            entries.sort_by(|a, b| {
                (!a.is_directory, a.name.to_lowercase(), &a.name).cmp(&(
                    !b.is_directory,
                    b.name.to_lowercase(),
                    &b.name,
                ))
            });
            Ok(Reply::Entries(entries))
        }
        Work::Fetch(address) => {
            let path = native(&address)?;
            let info = info_of(&address, &path);
            if !info.exists || info.is_directory {
                return Err(Failure::new(
                    Detail::NotFound,
                    format!("{} is not a file", path.display()),
                ));
            }
            Ok(Reply::Fetched {
                path: path.to_string_lossy().replace('\\', "/"),
                info,
            })
        }
        Work::Put {
            address,
            local,
            if_match,
            no_overwrite,
        } => {
            let path = native(&address)?;
            let there = info_of(&address, &path);
            if no_overwrite && there.exists {
                return Err(Failure::new(
                    Detail::AlreadyExists,
                    format!("{} already exists", path.display()),
                ));
            }
            if !if_match.is_empty() && there.etag != if_match {
                return Err(Failure::new(
                    Detail::PreconditionFailed,
                    format!("{} has changed", path.display()),
                ));
            }
            let bytes = std::fs::read(&local).map_err(|e| failure(Detail::LocalIo, &local, &e))?;
            let wrote = |e: std::io::Error| failure(Detail::Other, &path.display().to_string(), &e);
            if let Some(parent) = path.parent() {
                std::fs::create_dir_all(parent).map_err(wrote)?;
            }
            // A sibling renamed over the destination: a reader sees the
            // old bytes or the new.
            let mut sibling = path.clone().into_os_string();
            sibling.push(format!(".{}.tmp", std::process::id()));
            let sibling = PathBuf::from(sibling);
            std::fs::write(&sibling, bytes).map_err(wrote)?;
            if let Err(error) = std::fs::rename(&sibling, &path) {
                let _ = std::fs::remove_file(&sibling);
                return Err(wrote(error));
            }
            Ok(Reply::Info(info_of(&address, &path)))
        }
        Work::Roots => {
            let mut roots = Vec::new();
            if cfg!(windows) {
                for letter in 'A'..='Z' {
                    if Path::new(&format!("{letter}:\\")).is_dir() {
                        roots.push(Root {
                            name: format!("{letter}:"),
                            address: format!("file:///{letter}:/"),
                            backend: "file".into(),
                            local: true,
                            writable: true,
                            listable: true,
                            hidden: false,
                        });
                    }
                }
            } else {
                roots.push(Root {
                    name: "/".into(),
                    address: "file:///".into(),
                    backend: "file".into(),
                    local: true,
                    writable: true,
                    listable: true,
                    hidden: false,
                });
            }
            Ok(Reply::Roots(roots))
        }
    }
}

impl Storage for FsStorage {
    fn name(&self) -> &'static str {
        "files"
    }

    fn normalize(&self, address: &str, base_dir: &str) -> Result<String> {
        address::normalize(address, base_dir)
    }

    fn stat(&mut self, address: &str) -> Result<Ticket> {
        let address = address::normalize(address, "")?;
        self.start(Work::Stat(address))
    }

    fn list(&mut self, address: &str) -> Result<Ticket> {
        let address = address::normalize(address, "")?;
        self.start(Work::List(address))
    }

    fn fetch(&mut self, address: &str) -> Result<Ticket> {
        let address = address::normalize(address, "")?;
        self.start(Work::Fetch(address))
    }

    fn put(
        &mut self,
        address: &str,
        local_path: &str,
        if_match_etag: &str,
        no_overwrite: bool,
    ) -> Result<Ticket> {
        if !if_match_etag.is_empty() && no_overwrite {
            return Err(Error::new(
                Status::InvalidArgument,
                "put: an etag and no_overwrite together",
            ));
        }
        let address = address::normalize(address, "")?;
        self.start(Work::Put {
            address,
            local: local_path.to_string(),
            if_match: if_match_etag.to_string(),
            no_overwrite,
        })
    }

    fn roots(&mut self) -> Result<Ticket> {
        self.start(Work::Roots)
    }

    fn poll(&mut self, ticket: Ticket) -> Poll {
        let Some(slot) = self.slots.get_mut(&ticket.0) else {
            return Poll::Failed(Failure::new(Detail::Other, "no such request"));
        };
        if let Slot::Running(handle) = slot {
            if !handle.is_finished() {
                return Poll::Pending;
            }
            let Some(Slot::Running(handle)) = self.slots.remove(&ticket.0) else {
                return Poll::Pending;
            };
            let outcome = handle
                .join()
                .unwrap_or_else(|_| Err(Failure::new(Detail::Other, "the request's thread died")));
            self.slots.insert(ticket.0, Slot::Done(outcome));
        }
        match self.slots.get(&ticket.0) {
            Some(Slot::Done(Ok(reply))) => Poll::Done(reply.clone()),
            Some(Slot::Done(Err(failure))) => Poll::Failed(failure.clone()),
            _ => Poll::Pending,
        }
    }

    fn cancel(&mut self, _ticket: Ticket) {}

    fn release(&mut self, ticket: Ticket) {
        // A request still running finishes on its own; its thread is let go.
        self.slots.remove(&ticket.0);
    }
}

/// Polls until a request is no longer pending. For tests and tools with no
/// frames to spend; a window never calls this.
pub fn wait(storage: &mut dyn Storage, ticket: Ticket) -> Poll {
    loop {
        match storage.poll(ticket) {
            Poll::Pending => std::thread::yield_now(),
            done => return done,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scratch(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("ovrig-storage-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    fn done(storage: &mut FsStorage, ticket: Result<Ticket>) -> Reply {
        match wait(storage, ticket.unwrap()) {
            Poll::Done(reply) => reply,
            other => panic!("{other:?}"),
        }
    }

    fn failed(storage: &mut FsStorage, ticket: Result<Ticket>) -> Failure {
        match wait(storage, ticket.unwrap()) {
            Poll::Failed(failure) => failure,
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn a_directory_lists_directories_first_then_names_without_regard_to_case() {
        let dir = scratch("list");
        std::fs::create_dir(dir.join("Zeta")).unwrap();
        std::fs::write(dir.join("b.usda"), "b").unwrap();
        std::fs::write(dir.join("A b.txt"), "aa").unwrap();
        for mut storage in [FsStorage::inline(), FsStorage::new()] {
            let ticket = storage.list(dir.to_str().unwrap());
            let Reply::Entries(entries) = done(&mut storage, ticket) else {
                panic!("not a listing");
            };
            let names: Vec<&str> = entries.iter().map(|e| e.name.as_str()).collect();
            assert_eq!(names, ["Zeta", "A b.txt", "b.usda"]);
            assert!(entries[0].is_directory && entries[0].address.ends_with("/Zeta/"));
            assert!(entries[1].address.ends_with("/A%20b.txt"));
            assert_eq!(entries[1].size, Some(2));
        }
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn a_put_minds_no_overwrite_and_a_stale_etag() {
        let dir = scratch("put");
        let source = dir.join("source.usda");
        std::fs::write(&source, "#usda 1.0\n").unwrap();
        let target = dir.join("sub").join("new.usda");
        let (source, target) = (source.to_str().unwrap(), target.to_str().unwrap());
        let mut storage = FsStorage::inline();

        let ticket = storage.stat(target);
        let Reply::Info(missing) = done(&mut storage, ticket) else {
            panic!("not an info");
        };
        assert!(!missing.exists && missing.writable);

        let ticket = storage.put(target, source, "", true);
        let Reply::Info(put) = done(&mut storage, ticket) else {
            panic!("not an info");
        };
        assert!(put.exists && !put.etag.is_empty() && put.size == Some(10));
        assert_eq!(std::fs::read_to_string(target).unwrap(), "#usda 1.0\n");

        let ticket = storage.put(target, source, "", true);
        assert_eq!(failed(&mut storage, ticket).detail, Detail::AlreadyExists);
        let ticket = storage.put(target, source, "stale", false);
        assert_eq!(
            failed(&mut storage, ticket).detail,
            Detail::PreconditionFailed
        );
        let ticket = storage.put(target, source, &put.etag, false);
        assert!(matches!(done(&mut storage, ticket), Reply::Info(_)));
        assert!(storage.put(target, source, "x", true).is_err());

        let ticket = storage.fetch(target);
        let Reply::Fetched { path, info } = done(&mut storage, ticket) else {
            panic!("not a fetch");
        };
        assert!(path.ends_with("/sub/new.usda") && info.exists);
        let ticket = storage.fetch(dir.join("none.usda").to_str().unwrap());
        assert_eq!(failed(&mut storage, ticket).detail, Detail::NotFound);
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn a_url_has_no_route_through_plain_files_and_roots_are_local() {
        let mut storage = FsStorage::inline();
        let ticket = storage.fetch("https://example.com/a.usda");
        assert_eq!(failed(&mut storage, ticket).detail, Detail::NoRoute);
        let ticket = storage.roots();
        let Reply::Roots(roots) = done(&mut storage, ticket) else {
            panic!("not roots");
        };
        assert!(!roots.is_empty() && roots.iter().all(|r| r.local && r.listable));
        // A released ticket is gone.
        let ticket = storage.roots().unwrap();
        storage.release(ticket);
        assert!(matches!(storage.poll(ticket), Poll::Failed(_)));
    }

    #[test]
    fn the_user_directories_are_outside_any_checkout() {
        let dirs = Dirs::user();
        assert!(dirs.cache.is_absolute() && dirs.state.is_absolute());
        assert_ne!(dirs.cache, dirs.state);
    }
}
