//! `ovrig`: the ovRig executable.
//!
//! Opens a window on the viewport and timeline. `--headless` (or
//! `--frames N`) plays frames without a window and prints what it wired,
//! which is how CI runs it.

use ovrig_app::{App, Options};
use ovrig_render::Image;
use std::io::Write;
use std::process::ExitCode;

const USAGE: &str = "usage: ovrig [--layer FILE] [--backend null|ovrtx|metal] [--size WxH] [--workspace ID] [--present gpu|d3d12|vulkan|cpu] [--no-vsync] [--window-frames N] [--check-present] [--headless] [--frames N] [--save FILE.ppm]";

fn main() -> ExitCode {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let mut headless = !cfg!(feature = "window");
    if let Some(at) = args.iter().position(|a| a == "--headless") {
        headless = true;
        args.remove(at);
    }
    let mut frames = 48;
    if let Some(at) = args.iter().position(|a| a == "--frames") {
        match args.get(at + 1).and_then(|n| n.parse().ok()) {
            Some(n) => {
                frames = n;
                headless = true;
                args.drain(at..at + 2);
            }
            None => {
                eprintln!("ovrig: --frames needs a count\n{USAGE}");
                return ExitCode::from(2);
            }
        }
    }
    let mut save = None;
    if let Some(at) = args.iter().position(|a| a == "--save") {
        match args.get(at + 1) {
            Some(path) => {
                save = Some(path.clone());
                headless = true;
                args.drain(at..at + 2);
            }
            None => {
                eprintln!("ovrig: --save needs a file\n{USAGE}");
                return ExitCode::from(2);
            }
        }
    }
    let options = match Options::parse(args) {
        Ok(options) => options,
        Err(message) => {
            eprintln!("ovrig: {message}\n{USAGE}");
            return ExitCode::from(2);
        }
    };
    let app = match App::new(&options) {
        Ok(app) => app,
        Err(error) => {
            eprintln!("ovrig: {error}");
            return ExitCode::FAILURE;
        }
    };
    if let Some(note) = &app.renderer_note {
        eprintln!("ovrig: {note}");
    }
    if headless {
        run_headless(app, frames, save.as_deref())
    } else {
        run_window(app, &options)
    }
}

fn run_headless(mut app: App, frames: u32, save: Option<&str>) -> ExitCode {
    if let Err(error) = app.run_headless(frames) {
        eprintln!("ovrig: {error}");
        return ExitCode::FAILURE;
    }
    if let Some(path) = save {
        let mut window = Image::default();
        let written = app
            .present(&mut window)
            .map_err(|error| error.to_string())
            .and_then(|()| write_ppm(&window, path).map_err(|error| error.to_string()));
        if let Err(error) = written {
            eprintln!("ovrig: saving {path}: {error}");
            return ExitCode::FAILURE;
        }
    }
    println!(
        "ovrig: {} renderer, workspace {}, {} frames, generation {:?}, time {}",
        format!("{:?}", app.viewport.renderer().backend()).to_lowercase(),
        app.session.workspace,
        frames,
        app.viewport.renderer().published_generation(),
        app.session.time()
    );
    ExitCode::SUCCESS
}

/// Writes the composed window as a binary PPM.
fn write_ppm(image: &Image, path: &str) -> std::io::Result<()> {
    let mut bytes = format!("P6\n{} {}\n255\n", image.width, image.height).into_bytes();
    for pixel in &image.pixels {
        bytes.extend_from_slice(&[(pixel >> 16) as u8, (pixel >> 8) as u8, *pixel as u8]);
    }
    std::fs::File::create(path)?.write_all(&bytes)
}

#[cfg(feature = "window")]
fn run_window(app: App, options: &Options) -> ExitCode {
    match ovrig_app::shell::run(app, options) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("ovrig: {error}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(not(feature = "window"))]
fn run_window(_app: App, _options: &Options) -> ExitCode {
    unreachable!("without the window feature the binary always runs headless")
}
