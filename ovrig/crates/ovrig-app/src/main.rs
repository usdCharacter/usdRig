//! `ovrig`: the ovRig executable.
//!
//! Until the shell lands (milestone 1) this runs headless: it builds the app,
//! plays a few frames and prints what it wired, so CI can run it.

use ovrig_app::{App, Options};
use std::process::ExitCode;

fn main() -> ExitCode {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let mut frames = 48;
    if let Some(at) = args.iter().position(|a| a == "--frames") {
        if let Some(n) = args.get(at + 1).and_then(|n| n.parse().ok()) {
            frames = n;
            args.drain(at..at + 2);
        }
    }
    let options = match Options::parse(args) {
        Ok(options) => options,
        Err(message) => {
            eprintln!("ovrig: {message}");
            eprintln!("usage: ovrig [--layer FILE] [--backend null|ovrtx|metal] [--size WxH] [--workspace ID] [--frames N]");
            return ExitCode::from(2);
        }
    };
    let mut app = match App::new(&options) {
        Ok(app) => app,
        Err(error) => {
            eprintln!("ovrig: {error}");
            return ExitCode::FAILURE;
        }
    };
    if let Some(note) = &app.renderer_note {
        eprintln!("ovrig: {note}");
    }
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
