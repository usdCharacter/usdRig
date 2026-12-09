//! `ovrig`: the ovRig executable.
//!
//! Opens a window on the viewport and timeline. `--headless` (or
//! `--frames N`) plays frames without a window and prints what it wired,
//! which is how CI runs it.

use ovrig_app::{App, Options};
use std::process::ExitCode;

const USAGE: &str = "usage: ovrig [--layer FILE] [--backend null|ovrtx|metal] [--size WxH] [--workspace ID] [--headless] [--frames N]";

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
        run_headless(app, frames)
    } else {
        run_window(app)
    }
}

fn run_headless(mut app: App, frames: u32) -> ExitCode {
    if let Err(error) = app.run_headless(frames) {
        eprintln!("ovrig: {error}");
        return ExitCode::FAILURE;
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

#[cfg(feature = "window")]
fn run_window(app: App) -> ExitCode {
    match ovrig_app::shell::run(app) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("ovrig: {error}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(not(feature = "window"))]
fn run_window(_app: App) -> ExitCode {
    unreachable!("without the window feature the binary always runs headless")
}
