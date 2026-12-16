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

/// Where the pointer is on the desktop, in physical pixels.
#[cfg(target_os = "windows")]
pub fn cursor() -> Option<(f64, f64)> {
    let mut point = win32::Point { x: 0, y: 0 };
    // SAFETY: GetCursorPos writes one POINT through a valid pointer.
    let ok = unsafe { win32::GetCursorPos(&mut point) };
    (ok != 0).then(|| (f64::from(point.x), f64::from(point.y)))
}

/// Where the pointer is on the desktop: not known here.
#[cfg(not(target_os = "windows"))]
pub fn cursor() -> Option<(f64, f64)> {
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
