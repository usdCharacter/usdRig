//! The little of Win32 the windows need that winit does not give:
//! the pointer on the desktop while a window is carried, moving and sizing
//! a window in one step, and the rounded corners and border the desktop
//! window manager draws round a window without a title bar.
//!
//! Elsewhere the shell does without: it reckons the pointer from the
//! window's place and moves and sizes a window in two steps.
//!
//! On macOS it asks Core Graphics which mouse buttons are down, since the
//! system keeps a button's release to itself while it moves, zooms or
//! sizes a window.

use crate::chrome::Place;

#[cfg(target_os = "windows")]
mod win32 {
    use std::ffi::c_void;

    #[repr(C)]
    pub struct Point {
        pub x: i32,
        pub y: i32,
    }

    #[link(name = "user32")]
    extern "system" {
        pub fn GetCursorPos(point: *mut Point) -> i32;
        pub fn SetWindowPos(
            hwnd: isize,
            after: isize,
            x: i32,
            y: i32,
            cx: i32,
            cy: i32,
            flags: u32,
        ) -> i32;
    }

    #[link(name = "dwmapi")]
    extern "system" {
        pub fn DwmSetWindowAttribute(
            hwnd: isize,
            attribute: u32,
            value: *const c_void,
            size: u32,
        ) -> i32;
    }

    pub const SWP_NOZORDER: u32 = 0x0004;
    pub const SWP_NOACTIVATE: u32 = 0x0010;
    pub const DWMWA_WINDOW_CORNER_PREFERENCE: u32 = 33;
    pub const DWMWA_BORDER_COLOR: u32 = 34;
    pub const DWMWCP_ROUND: u32 = 2;
    pub const DWMWA_COLOR_NONE: u32 = 0xFFFF_FFFE;
}

/// Where the pointer is on the desktop, in physical pixels. `factor` is
/// the pixels to the system's point where it counts in points.
#[cfg(target_os = "windows")]
pub fn cursor(_factor: f64) -> Option<(f64, f64)> {
    let mut point = win32::Point { x: 0, y: 0 };
    // SAFETY: GetCursorPos writes one POINT through a valid pointer.
    let ok = unsafe { win32::GetCursorPos(&mut point) };
    (ok != 0).then(|| (f64::from(point.x), f64::from(point.y)))
}

/// Where the pointer is on the desktop, in physical pixels: the window
/// server's point, from the main display's top left, `factor` pixels to
/// the point as winit places windows.
#[cfg(target_os = "macos")]
pub fn cursor(factor: f64) -> Option<(f64, f64)> {
    #[repr(C)]
    struct CGPoint {
        x: f64,
        y: f64,
    }
    #[link(name = "CoreGraphics", kind = "framework")]
    extern "C" {
        fn CGEventCreate(source: *const std::ffi::c_void) -> *mut std::ffi::c_void;
        fn CGEventGetLocation(event: *const std::ffi::c_void) -> CGPoint;
    }
    #[link(name = "CoreFoundation", kind = "framework")]
    extern "C" {
        fn CFRelease(object: *const std::ffi::c_void);
    }
    // SAFETY: an event made with no source only reads the pointer's
    // position; it is released once read.
    unsafe {
        let event = CGEventCreate(std::ptr::null());
        if event.is_null() {
            return None;
        }
        let at = CGEventGetLocation(event);
        CFRelease(event);
        Some((at.x * factor, at.y * factor))
    }
}

/// Where the pointer is on the desktop: not known here.
#[cfg(not(any(target_os = "windows", target_os = "macos")))]
pub fn cursor(_factor: f64) -> Option<(f64, f64)> {
    None
}

/// Moves and sizes a window in one step, without raising or activating
/// it. Returns false where that cannot be done, and the shell does it
/// through winit.
#[cfg(target_os = "windows")]
pub fn place(hwnd: isize, place: Place) -> bool {
    let (x, y, w, h) = place;
    // SAFETY: SetWindowPos takes a window handle by value; a stale one
    // fails and returns 0.
    let ok = unsafe {
        win32::SetWindowPos(
            hwnd,
            0,
            x,
            y,
            w as i32,
            h as i32,
            win32::SWP_NOZORDER | win32::SWP_NOACTIVATE,
        )
    };
    ok != 0
}

/// Moving and sizing a window in one step: not here.
#[cfg(not(target_os = "windows"))]
pub fn place(_hwnd: isize, _place: Place) -> bool {
    false
}

#[cfg(target_os = "windows")]
fn set_attribute(hwnd: isize, attribute: u32, value: u32) {
    // SAFETY: the value is a u32 the call reads and does not keep. An
    // attribute the system does not know (before Windows 11) fails, and
    // the window keeps square corners and no border.
    unsafe {
        win32::DwmSetWindowAttribute(
            hwnd,
            attribute,
            (&value as *const u32).cast(),
            std::mem::size_of::<u32>() as u32,
        );
    }
}

/// Asks the window manager for rounded corners on a window with no title
/// bar, on Windows 11.
pub fn round_corners(hwnd: isize) {
    #[cfg(target_os = "windows")]
    set_attribute(
        hwnd,
        win32::DWMWA_WINDOW_CORNER_PREFERENCE,
        win32::DWMWCP_ROUND,
    );
    #[cfg(not(target_os = "windows"))]
    let _ = hwnd;
}

/// The window manager's border round a window: a quiet line, or none while
/// the window is lifted over its place.
pub fn border(hwnd: isize, on: bool) {
    #[cfg(target_os = "windows")]
    set_attribute(
        hwnd,
        win32::DWMWA_BORDER_COLOR,
        // COLORREF is 0x00BBGGRR.
        if on {
            0x0049_403a
        } else {
            win32::DWMWA_COLOR_NONE
        },
    );
    #[cfg(not(target_os = "windows"))]
    let _ = (hwnd, on);
}

/// The mouse buttons the system holds down now, as left, right and middle;
/// `None` where it cannot say.
#[cfg(target_os = "macos")]
pub fn mouse_buttons() -> Option<[bool; 3]> {
    #[link(name = "CoreGraphics", kind = "framework")]
    extern "C" {
        fn CGEventSourceButtonState(state: i32, button: u32) -> bool;
    }
    // kCGEventSourceStateCombinedSessionState; kCGMouseButtonLeft, Right
    // and Center.
    const COMBINED: i32 = 0;
    // SAFETY: a pure query of the window server's button state.
    Some(unsafe {
        [
            CGEventSourceButtonState(COMBINED, 0),
            CGEventSourceButtonState(COMBINED, 1),
            CGEventSourceButtonState(COMBINED, 2),
        ]
    })
}

/// The mouse buttons the system holds down now, as left, right and middle;
/// `None` where it cannot say.
#[cfg(not(target_os = "macos"))]
pub fn mouse_buttons() -> Option<[bool; 3]> {
    None
}

/// Puts the system's own window buttons (close, minimize, zoom) of the
/// window `view` is in with their middles at `centres`, in points from the
/// window's left, and `middle` points down from its top: into the strip's
/// notch, where they are the system's in every way, look, light and act.
/// The system lays them out again when the window changes, so this is
/// called each frame; a button already in place is left alone.
#[cfg(target_os = "macos")]
pub fn place_window_buttons(view: usize, centres: [f64; 3], middle: f64) {
    use std::ffi::{c_char, c_void};
    type Id = *mut c_void;
    type Sel = *const c_void;
    #[repr(C)]
    #[derive(Clone, Copy)]
    struct Point {
        x: f64,
        y: f64,
    }
    #[repr(C)]
    #[derive(Clone, Copy)]
    struct Size {
        w: f64,
        h: f64,
    }
    #[repr(C)]
    #[derive(Clone, Copy)]
    struct Frame {
        origin: Point,
        size: Size,
    }
    #[link(name = "objc")]
    extern "C" {
        fn objc_msgSend();
        #[cfg(target_arch = "x86_64")]
        fn objc_msgSend_stret();
        fn sel_registerName(name: *const c_char) -> Sel;
    }
    let sel = |name: &[u8]| unsafe { sel_registerName(name.as_ptr().cast()) };
    // SAFETY: each message is sent to a live AppKit object with the
    // signature the selector has; the view is the window's, alive while
    // the window is.
    unsafe {
        let send: extern "C" fn(Id, Sel) -> Id = std::mem::transmute(objc_msgSend as *const ());
        let send_index: extern "C" fn(Id, Sel, usize) -> Id =
            std::mem::transmute(objc_msgSend as *const ());
        #[cfg(target_arch = "x86_64")]
        let frame_of = |object: Id, selector: Sel| {
            let stret: extern "C" fn(*mut Frame, Id, Sel) =
                std::mem::transmute(objc_msgSend_stret as *const ());
            let mut out = Frame {
                origin: Point { x: 0.0, y: 0.0 },
                size: Size { w: 0.0, h: 0.0 },
            };
            stret(&mut out, object, selector);
            out
        };
        #[cfg(not(target_arch = "x86_64"))]
        let frame_of = |object: Id, selector: Sel| {
            let get: extern "C" fn(Id, Sel) -> Frame =
                std::mem::transmute(objc_msgSend as *const ());
            get(object, selector)
        };
        let convert: extern "C" fn(Id, Sel, Point, Id) -> Point =
            std::mem::transmute(objc_msgSend as *const ());
        let set_origin: extern "C" fn(Id, Sel, Point) =
            std::mem::transmute(objc_msgSend as *const ());

        let view = view as Id;
        if view.is_null() {
            return;
        }
        let window = send(view, sel(b"window\0"));
        if window.is_null() {
            return;
        }
        let content = send(window, sel(b"contentView\0"));
        if content.is_null() {
            return;
        }
        // The content view fills the window, its title bar too: its height
        // is the window's.
        let height = frame_of(content, sel(b"frame\0")).size.h;
        for (kind, centre) in centres.iter().enumerate() {
            let button = send_index(window, sel(b"standardWindowButton:\0"), kind);
            if button.is_null() {
                continue;
            }
            let holder = send(button, sel(b"superview\0"));
            if holder.is_null() {
                continue;
            }
            let frame = frame_of(button, sel(b"frame\0"));
            // From window coordinates, which rise from the bottom, to the
            // view that holds the button.
            let at = convert(
                holder,
                sel(b"convertPoint:fromView:\0"),
                Point {
                    x: *centre,
                    y: height - middle,
                },
                std::ptr::null_mut(),
            );
            let origin = Point {
                x: at.x - frame.size.w / 2.0,
                y: at.y - frame.size.h / 2.0,
            };
            if (origin.x - frame.origin.x).abs() > 0.25 || (origin.y - frame.origin.y).abs() > 0.25
            {
                set_origin(button, sel(b"setFrameOrigin:\0"), origin);
            }
        }
    }
}

/// Whether the window `view` is in fills the screen as the system's full
/// screen mode does it: its style mask has NSWindowStyleMaskFullScreen.
#[cfg(target_os = "macos")]
pub fn full_screen(view: usize) -> bool {
    use std::ffi::{c_char, c_void};
    type Id = *mut c_void;
    type Sel = *const c_void;
    #[link(name = "objc")]
    extern "C" {
        fn objc_msgSend();
        fn sel_registerName(name: *const c_char) -> Sel;
    }
    const FULL_SCREEN: usize = 1 << 14;
    // SAFETY: `window` and `styleMask` are sent to the live view and its
    // window with the signatures they have.
    unsafe {
        let send: extern "C" fn(Id, Sel) -> Id = std::mem::transmute(objc_msgSend as *const ());
        let mask: extern "C" fn(Id, Sel) -> usize = std::mem::transmute(objc_msgSend as *const ());
        let view = view as Id;
        if view.is_null() {
            return false;
        }
        let window = send(view, sel_registerName(c"window".as_ptr()));
        !window.is_null()
            && mask(window, sel_registerName(c"styleMask".as_ptr())) & FULL_SCREEN != 0
    }
}
