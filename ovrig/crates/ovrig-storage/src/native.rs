//! The storage over `ovrigStorage` (the ovstorage SDK).
#![allow(unsafe_code)]

use crate::{Detail, Dirs, Entry, Failure, Info, Poll, Reply, Root, Storage, Ticket};
use ovrig_sys as sys;
use ovrig_types::{Error, Result, Status, ABI_VERSION};
use std::collections::HashMap;

fn s(text: &str) -> sys::ovrig_str_t {
    sys::ovrig_str_t::borrowed(text)
}

fn last_error(context: &str) -> String {
    // SAFETY: a view of a thread-local string, valid until the next call on
    // this thread; it is copied at once.
    let message = unsafe { sys::ovrig_storage_last_error().to_string_lossy() };
    format!("{context}: {message}")
}

fn check(raw: i32, context: &str) -> Result<()> {
    match Status::from_raw(raw) {
        Status::Ok => Ok(()),
        status => Err(Error::new(status, last_error(context))),
    }
}

/// Copies a view the library keeps valid until the request's release.
fn text(view: sys::ovrig_str_t) -> String {
    // SAFETY: the library hands out views of `size` readable bytes.
    unsafe { view.to_string_lossy() }
}

fn detail(raw: sys::ovrig_storage_detail_t) -> Detail {
    match raw {
        1 => Detail::NotFound,
        2 => Detail::AlreadyExists,
        3 => Detail::PreconditionFailed,
        4 => Detail::PermissionDenied,
        5 => Detail::Unsupported,
        6 => Detail::NoRoute,
        7 => Detail::Cancelled,
        8 => Detail::InvalidAddress,
        9 => Detail::Transient,
        10 => Detail::AuthRequired,
        11 => Detail::LocalIo,
        12 => Detail::ShutDown,
        _ => Detail::Other,
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Kind {
    Info,
    Entries,
    Fetch,
    Roots,
}

struct Request {
    raw: *mut sys::ovrig_storage_request_t,
    kind: Kind,
    done: Option<Poll>,
}

/// A storage owned by `ovrigStorage`.
pub struct NativeStorage {
    raw: *mut sys::ovrig_storage_t,
    next: u64,
    requests: HashMap<u64, Request>,
}

// SAFETY: a storage has one owner at a time and can change hands between
// calls: the library ties nothing to the creating thread but its last
// error, which `check` reads on the calling thread right after the call
// that set it. It is created on a helper thread and then moved to the
// thread that polls it.
unsafe impl Send for NativeStorage {}

impl NativeStorage {
    /// Loads the SDK's plugins and builds the storage stack. Blocks while
    /// it does, about a second. `Unavailable` when the library was built
    /// without the SDK.
    pub fn create(dirs: &Dirs) -> Result<NativeStorage> {
        // SAFETY: no arguments; reads a constant.
        if !unsafe { sys::ovrig_storage_available() } {
            return Err(Error::new(
                Status::Unavailable,
                "ovrigStorage was built without the ovstorage SDK",
            ));
        }
        for dir in [&dirs.cache, &dirs.state] {
            std::fs::create_dir_all(dir).map_err(|e| {
                Error::new(
                    Status::Error,
                    format!("no directory {}: {e}", dir.display()),
                )
            })?;
        }
        let cache = dirs.cache.to_string_lossy().into_owned();
        let state = dirs.state.to_string_lossy().into_owned();
        let desc = sys::ovrig_storage_desc_t {
            abi_version: ABI_VERSION,
            plugin_dir: sys::ovrig_str_t::EMPTY,
            cache_dir: s(&cache),
            state_dir: s(&state),
            auth_dir: sys::ovrig_str_t::EMPTY,
            connections_toml: sys::ovrig_str_t::EMPTY,
            anonymous_cloud: true,
        };
        let mut raw = std::ptr::null_mut();
        // SAFETY: desc, its strings and raw outlive the call; the library
        // copies what it keeps.
        check(
            unsafe { sys::ovrig_storage_create(&desc, &mut raw) },
            "storage",
        )?;
        Ok(NativeStorage {
            raw,
            next: 1,
            requests: HashMap::new(),
        })
    }

    /// The backends the storage tried to set up: name, whether it is
    /// available and, when not, why.
    pub fn backends(&self) -> Vec<(String, bool, String)> {
        // SAFETY: a live storage.
        let count = unsafe { sys::ovrig_storage_backend_count(self.raw) };
        (0..count)
            .filter_map(|i| {
                let mut out = sys::ovrig_storage_backend_t {
                    name: sys::ovrig_str_t::EMPTY,
                    message: sys::ovrig_str_t::EMPTY,
                    available: false,
                };
                // SAFETY: out outlives the call; the views are copied below
                // and stay valid until the storage is destroyed.
                let status = unsafe { sys::ovrig_storage_backend(self.raw, i, &mut out) };
                (status == 0).then(|| (text(out.name), out.available, text(out.message)))
            })
            .collect()
    }

    fn track(&mut self, raw: *mut sys::ovrig_storage_request_t, kind: Kind) -> Ticket {
        let id = self.next;
        self.next += 1;
        self.requests.insert(
            id,
            Request {
                raw,
                kind,
                done: None,
            },
        );
        Ticket(id)
    }

    fn info(raw: *const sys::ovrig_storage_request_t) -> Info {
        let mut out = sys::ovrig_storage_info_t {
            address: sys::ovrig_str_t::EMPTY,
            exists: false,
            is_directory: false,
            has_size: false,
            size: 0,
            has_modified: false,
            modified_unix_nanos: 0,
            etag: sys::ovrig_str_t::EMPTY,
            writable: false,
        };
        // SAFETY: a finished request the caller still holds; out outlives
        // the call and its views are copied before the release.
        if unsafe { sys::ovrig_storage_request_info(raw, &mut out) } != 0 {
            return Info::default();
        }
        Info {
            address: text(out.address),
            exists: out.exists,
            is_directory: out.is_directory,
            size: out.has_size.then_some(out.size),
            modified: out.has_modified.then_some(out.modified_unix_nanos),
            etag: text(out.etag),
            writable: out.writable,
        }
    }

    fn reply(raw: *const sys::ovrig_storage_request_t, kind: Kind) -> Reply {
        match kind {
            Kind::Info => Reply::Info(Self::info(raw)),
            Kind::Fetch => Reply::Fetched {
                // SAFETY: a finished request the caller still holds.
                path: text(unsafe { sys::ovrig_storage_request_local_path(raw) }),
                info: Self::info(raw),
            },
            Kind::Entries => {
                // SAFETY: a finished request the caller still holds.
                let count = unsafe { sys::ovrig_storage_request_entry_count(raw) };
                let entries = (0..count)
                    .filter_map(|i| {
                        let mut out = sys::ovrig_storage_entry_t {
                            name: sys::ovrig_str_t::EMPTY,
                            address: sys::ovrig_str_t::EMPTY,
                            is_directory: false,
                            has_size: false,
                            size: 0,
                            has_modified: false,
                            modified_unix_nanos: 0,
                        };
                        // SAFETY: out outlives the call; its views are
                        // copied before the release.
                        let status = unsafe { sys::ovrig_storage_request_entry(raw, i, &mut out) };
                        (status == 0).then(|| Entry {
                            name: text(out.name),
                            address: text(out.address),
                            is_directory: out.is_directory,
                            size: out.has_size.then_some(out.size),
                            modified: out.has_modified.then_some(out.modified_unix_nanos),
                        })
                    })
                    .collect();
                Reply::Entries(entries)
            }
            Kind::Roots => {
                // SAFETY: a finished request the caller still holds.
                let count = unsafe { sys::ovrig_storage_request_root_count(raw) };
                let roots = (0..count)
                    .filter_map(|i| {
                        let mut out = sys::ovrig_storage_root_t {
                            name: sys::ovrig_str_t::EMPTY,
                            address: sys::ovrig_str_t::EMPTY,
                            backend: sys::ovrig_str_t::EMPTY,
                            local: false,
                            writable: false,
                            listable: false,
                            hidden: false,
                        };
                        // SAFETY: out outlives the call; its views are
                        // copied before the release.
                        let status = unsafe { sys::ovrig_storage_request_root(raw, i, &mut out) };
                        (status == 0).then(|| Root {
                            name: text(out.name),
                            address: text(out.address),
                            backend: text(out.backend),
                            local: out.local,
                            writable: out.writable,
                            listable: out.listable,
                            hidden: out.hidden,
                        })
                    })
                    .collect();
                Reply::Roots(roots)
            }
        }
    }
}

impl Drop for NativeStorage {
    fn drop(&mut self) {
        for request in self.requests.values() {
            // SAFETY: each request came from this storage and is released
            // once; a pending one is cancelled first so it does not run on.
            unsafe {
                sys::ovrig_storage_request_cancel(request.raw);
                sys::ovrig_storage_request_release(request.raw);
            }
        }
        // SAFETY: raw came from ovrig_storage_create and is destroyed once.
        unsafe { sys::ovrig_storage_destroy(self.raw) };
    }
}

impl Storage for NativeStorage {
    fn name(&self) -> &'static str {
        "ovstorage"
    }

    fn normalize(&self, address: &str, base_dir: &str) -> Result<String> {
        let mut buffer = vec![0u8; address.len() * 3 + base_dir.len() * 3 + 64];
        loop {
            let mut size = 0usize;
            // SAFETY: the strings are borrowed for the call; buffer holds
            // its length in bytes and size outlives the call.
            let status = unsafe {
                sys::ovrig_storage_normalize(
                    s(address),
                    s(base_dir),
                    buffer.as_mut_ptr() as *mut std::os::raw::c_char,
                    buffer.len(),
                    &mut size,
                )
            };
            if status != 0 && size > buffer.len() {
                buffer.resize(size, 0);
                continue;
            }
            check(status, "address")?;
            buffer.truncate(size);
            return String::from_utf8(buffer)
                .map_err(|_| Error::new(Status::Error, "address: not UTF-8"));
        }
    }

    fn stat(&mut self, address: &str) -> Result<Ticket> {
        let mut raw = std::ptr::null_mut();
        // SAFETY: the address is borrowed for the call; raw outlives it.
        check(
            unsafe { sys::ovrig_storage_stat(self.raw, s(address), &mut raw) },
            "stat",
        )?;
        Ok(self.track(raw, Kind::Info))
    }

    fn list(&mut self, address: &str) -> Result<Ticket> {
        let mut raw = std::ptr::null_mut();
        // SAFETY: the address is borrowed for the call; raw outlives it.
        check(
            unsafe { sys::ovrig_storage_list(self.raw, s(address), &mut raw) },
            "list",
        )?;
        Ok(self.track(raw, Kind::Entries))
    }

    fn fetch(&mut self, address: &str) -> Result<Ticket> {
        let mut raw = std::ptr::null_mut();
        // SAFETY: the address is borrowed for the call; raw outlives it.
        check(
            unsafe { sys::ovrig_storage_fetch(self.raw, s(address), &mut raw) },
            "fetch",
        )?;
        Ok(self.track(raw, Kind::Fetch))
    }

    fn put(
        &mut self,
        address: &str,
        local_path: &str,
        if_match_etag: &str,
        no_overwrite: bool,
    ) -> Result<Ticket> {
        let mut raw = std::ptr::null_mut();
        // SAFETY: the strings are borrowed for the call; raw outlives it.
        check(
            unsafe {
                sys::ovrig_storage_put(
                    self.raw,
                    s(address),
                    s(local_path),
                    s(if_match_etag),
                    no_overwrite,
                    &mut raw,
                )
            },
            "put",
        )?;
        Ok(self.track(raw, Kind::Info))
    }

    fn roots(&mut self) -> Result<Ticket> {
        let mut raw = std::ptr::null_mut();
        // SAFETY: raw outlives the call.
        check(
            unsafe { sys::ovrig_storage_roots(self.raw, &mut raw) },
            "roots",
        )?;
        Ok(self.track(raw, Kind::Roots))
    }

    fn poll(&mut self, ticket: Ticket) -> Poll {
        let Some(request) = self.requests.get_mut(&ticket.0) else {
            return Poll::Failed(Failure::new(Detail::Other, "no such request"));
        };
        if let Some(done) = &request.done {
            return done.clone();
        }
        // SAFETY: a request this storage holds; one atomic read.
        let status = unsafe { sys::ovrig_storage_request_status(request.raw) };
        let done = match Status::from_raw(status) {
            Status::Pending => return Poll::Pending,
            Status::Ok => Poll::Done(Self::reply(request.raw, request.kind)),
            _ => Poll::Failed(Failure {
                // SAFETY: a finished request this storage holds.
                detail: detail(unsafe { sys::ovrig_storage_request_detail(request.raw) }),
                message: text(unsafe { sys::ovrig_storage_request_message(request.raw) }),
            }),
        };
        request.done = Some(done.clone());
        done
    }

    fn cancel(&mut self, ticket: Ticket) {
        if let Some(request) = self.requests.get(&ticket.0) {
            // SAFETY: a request this storage holds.
            unsafe { sys::ovrig_storage_request_cancel(request.raw) };
        }
    }

    fn release(&mut self, ticket: Ticket) {
        if let Some(request) = self.requests.remove(&ticket.0) {
            // SAFETY: the request leaves the map, so it is released once.
            unsafe { sys::ovrig_storage_request_release(request.raw) };
        }
    }
}
