//! `--script FILE`: input played into the window, one step a frame.
//!
//! A script drives the real window, renderer and presenter through the same
//! entry points the platform events use ([`App::pointer`](crate::App::pointer)
//! and [`App::key`](crate::App::key)), without moving the system cursor or
//! touching the keyboard, so it can run on a desktop someone is using. It
//! exists to exercise tools on real rigs and catch what breaks.
//!
//! One command a line; `#` starts a comment. Positions are fractions of the
//! viewport (0..1, from its top left), so a script works at any size.
//!
//! ```text
//! wait 30                 # let 30 frames go by
//! click 0.5 0.4           # press and release the left button
//! click 0.5 0.4 shift     # ... with Shift held (shift, ctrl, alt), or the
//!                         # middle button (middle)
//! drag 0.2 0.2 0.6 0.7    # press, move in 12 steps, release
//! drag 0.2 0.2 0.6 0.7 30 # ... in 30 steps
//! press 0.2 0.2          # a drag a step at a time: the button goes down,
//! move 0.4 0.5            # ... the pointer moves with it held,
//! release 0.4 0.5         # ... and it comes up, each in a frame of its own
//! hover 0.5 0.5           # move without a button
//! together 4              # the next 4 steps in one frame, as a hand sends
//!                         # several samples between two frames
//! live on                 # steps play while a commit has the scene, as a
//!                         # hand keeps moving; `live off` waits for it again
//! scroll 0.1 0.3 -3       # turn the wheel there: 3 lines toward the user
//! menu 0.5 0.5 0.5 0.4    # right button: open the pie menu, let go on a wedge
//! menu 0.5 0.5            # ... let go on the spot, which pins the menu open
//! key p                   # a key chord: p, shift+p, ctrl+z, space, escape
//! keydown x               # a key going down and staying down (a held
//! keyup x                 # snap key), and coming up again
//! type 12.5               # text into the open field, then Enter
//! type 12.5 nosubmit      # ... without Enter
//! command gizmo.rotate    # a tool or menu command, as its hotkey or menu item runs it
//! workspace rig.rig       # the workspace ring's item: command workspace.rig.rig
//! resize 1200 700         # ask the window system for a new size
//! report                  # print the selection and the time
//! probe L_Hand            # print a mover's world position
//! value L_Arm avars:ikfk  # print an attribute of a mover, or of a prim by path
//! select L_Hand R_Hand    # set the selection by mover name (setup, not input)
//! save shot.ppm           # save the window as the presenter shows it
//! ```
//!
//! A script can check what it did, which makes it a regression test on a
//! real rig. A check that does not hold prints `ovrig: FAILED:` and the run
//! exits with an error once the script is done.
//!
//! ```text
//! keep wrist_l_def                     # remember a mover's world position
//! expect same wrist_l_def 0.01         # ... it is still within 0.01 of that
//! expect moved wrist_l_def 5           # ... it is at least 5 from that
//! keep points                          # remember every mesh point the
//!                                      # renderer was last given
//! expect points moved 0.5              # ... one of them is at least 0.5
//!                                      # from that
//! expect points same 0.001             # ... all are within 0.001 of that
//! expect at Wrist 3.46 16 0            # a mover's world position, within 0.001
//! expect at Wrist 3.46 16 0 0.01       # ... within 0.01
//! expect value L_Arm avars:ikfk 1      # an attribute's value, within 0.001
//! expect value L_Arm avars:ikfk 1 0.1  # ... within 0.1
//! expect selected L_ArmIK              # the selection, by prim name, in order
//! expect selected                      # ... is empty
//! expect framed                        # the camera is outside everything
//!                                      # drawn and sees all of it
//! expect keys 1001 1024 1048           # the timeline's key lane holds these
//!                                      # frames and no others
//! expect keys                          # ... is empty
//! expect cached 48                     # this many of the timeline's frames
//!                                      # are ready in the frame cache
//! expect warmed 40                     # the background workers have
//!                                      # delivered at least this many frames
//! expect tool graph_editor open keys=3 # a tool's line on its own state has
//!                                      # each of these words
//! expect notice locked                 # the note about a declined input has
//!                                      # each of these words
//! expect notice                        # ... no note is up
//! sample bare 0.17 0.07                # remember the window's colour there
//! expect colour bare 0.17 0.07 same    # the colour there now is that one,
//!                                      # within 8 of 255 a channel
//! expect colour bare 0.3 0.1 differs 40 # ... is more than 40 from it
//! lap                                  # start timing frames afresh
//! lap drag                             # print the frames since the last lap:
//!                                      # their count, mean and worst time
//! expect lap 25                        # that lap's mean frame was under 25 ms
//! expect worst 40                      # ... and its slowest under 40 ms
//! expect commit away                   # since the last such check an edit
//!                                      # landed, and none of it was written
//!                                      # on the thread that draws
//! ```
//!
//! A line `NAME = text` names some text, and `$NAME` on a later line stands
//! for it, which keeps long prim paths out of the checks:
//!
//! ```text
//! L = /Shot/HeroArm/Rig/AnimLayers
//! expect value $L/Wave rigExec:mute 1
//! ```
//!
//! The window closes after the last step and the shell prints what each
//! `report` saw.

use crate::App;
use ovrig_input::{KeyChord, TextInput};
use ovrig_types::{math, Modifiers, PointerPhase};
use std::collections::HashMap;

/// Something a script expects of the app.
#[derive(Clone, Debug, PartialEq)]
pub enum Check {
    /// The mover is within this distance of where `keep` saw it.
    Same(String, f64),
    /// The mover is at least this far from where `keep` saw it.
    Moved(String, f64),
    /// The mover is at this world position, within the tolerance.
    At {
        /// The mover's name.
        name: String,
        /// Where it should be.
        position: math::Vec3,
        /// How far off it may be.
        tolerance: f64,
    },
    /// The attribute of a mover, or of a prim by path, has this first
    /// value, within the tolerance.
    Value {
        /// The mover's name or the prim's path.
        prim: String,
        /// The attribute's name.
        attribute: String,
        /// What it should be.
        value: f64,
        /// How far off it may be.
        tolerance: f64,
    },
    /// The selection is these prims, by name, in order.
    Selected(Vec<String>),
    /// The camera is outside the box around everything drawn, and every
    /// corner of the box is in the viewport.
    Framed,
    /// Some point of a mesh the renderer was given is at least this far
    /// from where `keep points` saw it.
    PointsMoved(f64),
    /// Every point the renderer was given is within this distance of
    /// where `keep points` saw it.
    PointsSame(f64),
    /// The last lap's mean frame took less than this many milliseconds.
    Lap(f64),
    /// The last lap's slowest frame took less than this many milliseconds.
    Worst(f64),
    /// Since the last such check, transactions landed, none was refused
    /// and all of them were applied away from the thread that draws.
    CommitAway,
    /// The timeline's key lane holds exactly these frames.
    Keys(Vec<f64>),
    /// Exactly this many frames of the timeline are ready in the cache.
    Cached(usize),
    /// The background workers have delivered at least this many frames.
    Warmed(u64),
    /// A tool's line on its state has every one of these words.
    Tool(String, Vec<String>),
    /// The note about a declined input has every one of these words; with
    /// none, no note is up.
    Notice(Vec<String>),
    /// The window's colour at a viewport fraction, against a `sample`.
    Colour {
        /// The sample's name.
        name: String,
        /// Fraction of the viewport width.
        x: f32,
        /// Fraction of the viewport height.
        y: f32,
        /// Whether the colour should match the sample, or differ from it.
        same: bool,
        /// The largest difference in a channel that still matches, of 255.
        tolerance: u8,
    },
}

/// What a script has remembered and how its checks have gone.
#[derive(Debug, Default)]
pub struct Ledger {
    kept: HashMap<String, math::Vec3>,
    points: Vec<(ovrig_types::PathId, Vec<f32>)>,
    colours: HashMap<String, [u8; 3]>,
    /// The mean frame time of the last `lap`, in milliseconds.
    pub lap_ms: Option<f64>,
    /// The slowest frame of the last `lap`, in milliseconds.
    pub worst_ms: Option<f64>,
    /// The commit log and this thread's stage writes, as of the last
    /// `expect commit away`.
    commits: (crate::CommitLog, u64),
    /// Checks that did not hold.
    pub failed: u32,
}

impl Ledger {
    /// Remembers where a mover is. False when there is no such mover.
    pub fn keep(&mut self, app: &App, name: &str) -> bool {
        match app.probe(name) {
            Some(at) => {
                self.kept.insert(name.to_string(), at);
                true
            }
            None => {
                self.failed += 1;
                false
            }
        }
    }

    /// Runs one check: what it found when it holds, why not otherwise.
    pub fn check(&mut self, app: &mut App, check: &Check) -> Result<String, String> {
        let outcome = self.outcome(app, check);
        if outcome.is_err() {
            self.failed += 1;
        }
        outcome
    }

    /// Remembers a colour the window showed.
    pub fn sample(&mut self, name: &str, colour: [u8; 3]) {
        self.colours.insert(name.to_string(), colour);
    }

    /// Runs a [`Check::Colour`] against the colour the window shows there.
    pub fn check_colour(&mut self, check: &Check, shown: [u8; 3]) -> Result<String, String> {
        let outcome = self.colour_outcome(check, shown);
        if outcome.is_err() {
            self.failed += 1;
        }
        outcome
    }

    fn colour_outcome(&self, check: &Check, shown: [u8; 3]) -> Result<String, String> {
        let Check::Colour {
            name,
            x,
            y,
            same,
            tolerance,
        } = check
        else {
            return Err("not a colour check".into());
        };
        let kept = self
            .colours
            .get(name)
            .ok_or(format!("{name} was never sampled"))?;
        let far = (0..3)
            .map(|i| kept[i].abs_diff(shown[i]))
            .max()
            .unwrap_or(0);
        let found = format!("{shown:?} at {x} {y} is {far} from {name} {kept:?}");
        match (*same, far <= *tolerance) {
            (true, true) | (false, false) => Ok(found),
            (true, false) => Err(format!("{found}, more than {tolerance}")),
            (false, true) => Err(format!("{found}, not more than {tolerance}")),
        }
    }

    /// Remembers every mesh point the renderer was last given. Returns
    /// how many there are.
    pub fn keep_points(&mut self, app: &App) -> usize {
        self.points = app.shown_points();
        self.points.iter().map(|(_, p)| p.len() / 3).sum()
    }

    /// How far the mesh point that moved most is from where `keep_points`
    /// saw it, and how many points were compared.
    fn points_travelled(&self, app: &App) -> Result<(f64, usize), String> {
        if self.points.is_empty() {
            return Err("no mesh points were kept".into());
        }
        let now = app.shown_points();
        let (mut far, mut count) = (0.0f64, 0);
        for (id, kept) in &self.points {
            let shown = now
                .iter()
                .find(|(other, _)| other == id)
                .map(|(_, points)| points)
                .filter(|points| points.len() == kept.len())
                .ok_or("a kept mesh is no longer drawn with the same points")?;
            for (a, b) in kept.chunks(3).zip(shown.chunks(3)) {
                let d = (0..3)
                    .map(|k| f64::from(a[k] - b[k]).powi(2))
                    .sum::<f64>()
                    .sqrt();
                far = far.max(d);
                count += 1;
            }
        }
        Ok((far, count))
    }

    fn travelled(&self, app: &App, name: &str) -> Result<f64, String> {
        let kept = self
            .kept
            .get(name)
            .ok_or(format!("{name} was never kept"))?;
        let now = app.probe(name).ok_or(format!("no mover named {name}"))?;
        Ok(math::length(math::sub(now, *kept)))
    }

    fn outcome(&mut self, app: &mut App, check: &Check) -> Result<String, String> {
        match check {
            Check::Same(name, within) => {
                let far = self.travelled(app, name)?;
                if far <= *within {
                    Ok(format!("{name} is where it was (moved {far:.5})"))
                } else {
                    Err(format!("{name} moved {far:.5}, more than {within}"))
                }
            }
            Check::Moved(name, least) => {
                let far = self.travelled(app, name)?;
                if far >= *least {
                    Ok(format!("{name} moved {far:.4}"))
                } else {
                    Err(format!("{name} moved {far:.5}, less than {least}"))
                }
            }
            Check::At {
                name,
                position,
                tolerance,
            } => {
                let now = app.probe(name).ok_or(format!("no mover named {name}"))?;
                let far = math::length(math::sub(now, *position));
                let [x, y, z] = now;
                if far <= *tolerance {
                    Ok(format!("{name} is at {x:.4} {y:.4} {z:.4}"))
                } else {
                    Err(format!(
                        "{name} is at {x:.4} {y:.4} {z:.4}, {far:.5} from {position:?}"
                    ))
                }
            }
            Check::Value {
                prim,
                attribute,
                value,
                tolerance,
            } => {
                let found = app
                    .value(prim, attribute)
                    .and_then(|values| values.first().copied())
                    .ok_or(format!("{prim}.{attribute} has no value"))?;
                if (found - value).abs() <= *tolerance {
                    Ok(format!("{prim}.{attribute} is {found:.4}"))
                } else {
                    Err(format!("{prim}.{attribute} is {found:.4}, not {value}"))
                }
            }
            Check::Selected(names) => {
                let selected = app.selected_names();
                if selected == *names {
                    Ok(format!("selected [{}]", selected.join(", ")))
                } else {
                    Err(format!(
                        "selected [{}], not [{}]",
                        selected.join(", "),
                        names.join(", ")
                    ))
                }
            }
            Check::Framed => app.framed(),
            Check::Keys(frames) => {
                let keys = app.lane_keys();
                if keys == *frames {
                    Ok(format!("key lane holds {keys:?}"))
                } else {
                    Err(format!("key lane holds {keys:?}, not {frames:?}"))
                }
            }
            Check::Cached(count) => {
                let ready = app
                    .scene
                    .frame_states(app.session.range)
                    .iter()
                    .filter(|s| **s == ovrig_types::FrameState::Cached)
                    .count();
                if ready == *count {
                    Ok(format!("{ready} frames are cached"))
                } else {
                    Err(format!("{ready} frames are cached, not {count}"))
                }
            }
            Check::Warmed(least) => {
                let warmed = app.warmed();
                if warmed >= *least {
                    Ok(format!("{warmed} frames warmed"))
                } else {
                    Err(format!("{warmed} frames warmed, fewer than {least}"))
                }
            }
            Check::Notice(words) => {
                let line = app.notice().unwrap_or("");
                match words.iter().find(|w| !line.contains(w.as_str())) {
                    None if !words.is_empty() || line.is_empty() => Ok(format!("notice: {line}")),
                    None => Err(format!("a notice is up: {line}")),
                    Some(word) => Err(format!("the notice has no {word}: {line}")),
                }
            }
            Check::Tool(id, words) => {
                let line = if id == "timeline" {
                    format!("{} time={}", app.timeline.describe(), app.session.time())
                } else if id == "view_cube" {
                    app.viewport.describe_cube()
                } else {
                    app.host
                        .describe(id)
                        .ok_or(format!("the tool {id} says nothing about itself"))?
                };
                let has: Vec<&str> = line.split(' ').collect();
                match words.iter().find(|w| !has.contains(&w.as_str())) {
                    None => Ok(format!("{id}: {line}")),
                    Some(word) => Err(format!("{id} has no {word}: {line}")),
                }
            }
            Check::Lap(below) => {
                let mean = self.lap_ms.ok_or("no lap was timed")?;
                if mean < *below {
                    Ok(format!("the lap's frames took {mean:.2} ms each"))
                } else {
                    Err(format!(
                        "the lap's frames took {mean:.2} ms each, not under {below}"
                    ))
                }
            }
            Check::PointsMoved(least) => {
                let (far, count) = self.points_travelled(app)?;
                if far >= *least {
                    Ok(format!("of {count} mesh points one moved {far:.4}"))
                } else {
                    Err(format!(
                        "of {count} mesh points none moved more than {far:.5}, less than {least}"
                    ))
                }
            }
            Check::PointsSame(within) => {
                let (far, count) = self.points_travelled(app)?;
                if far <= *within {
                    Ok(format!(
                        "{count} mesh points are where they were (moved {far:.5})"
                    ))
                } else {
                    Err(format!("a mesh point moved {far:.5}, more than {within}"))
                }
            }
            Check::Worst(below) => {
                let worst = self.worst_ms.ok_or("no lap was timed")?;
                if worst < *below {
                    Ok(format!("the lap's slowest frame took {worst:.2} ms"))
                } else {
                    Err(format!(
                        "the lap's slowest frame took {worst:.2} ms, not under {below}"
                    ))
                }
            }
            Check::CommitAway => {
                let (was, wrote) = self.commits;
                let (now, writes) = (app.commit_log(), app.authored_here());
                self.commits = (now, writes);
                let landed = now.landed - was.landed;
                let here = writes - wrote;
                let found = format!(
                    "{landed} landed away from this thread over {} held frames, \
                     {} refused, {here} written on this thread",
                    now.held_frames - was.held_frames,
                    now.refused - was.refused,
                );
                if landed > 0 && now.refused == was.refused && here == 0 {
                    Ok(format!("commits: {found}"))
                } else {
                    Err(format!(
                        "a commit blocked this thread or did not land: {found}"
                    ))
                }
            }
            Check::Colour { .. } => Err("a colour check needs the presented window".into()),
        }
    }
}

/// One frame's worth of a script.
#[derive(Clone, Debug, PartialEq)]
pub enum Step {
    /// Nothing; a frame goes by.
    Wait,
    /// The next steps of this count are played in one frame, as a hand
    /// sends several samples between two frames.
    Together(u32),
    /// Whether steps are played while a commit has the scene, as a hand
    /// keeps moving, and not held until it is back.
    Live(bool),
    /// A mouse sample at a viewport fraction.
    Pointer {
        /// Down, move or up.
        phase: PointerPhase,
        /// Fraction of the viewport width.
        x: f32,
        /// Fraction of the viewport height.
        y: f32,
        /// Held modifiers.
        modifiers: Modifiers,
        /// Whether it is the right button (the pen's barrel), which opens
        /// the menu, and not the left.
        menu: bool,
        /// The middle button, and not the left.
        middle: bool,
    },
    /// The wheel turned this many lines where the pointer is.
    Scroll(f32),
    /// A key chord pressed and let go.
    Key(KeyChord),
    /// A key chord going down, to hold.
    KeyDown(KeyChord),
    /// A held key coming up, by its name.
    KeyUp(String),
    /// Text for the open field.
    Text(TextInput),
    /// A tool or menu command by id.
    Command(String),
    /// A new window size to ask for.
    Resize(u32, u32),
    /// Print a mover's world position.
    Probe(String),
    /// Print an attribute's value: the mover's name or a prim's path, then
    /// the attribute's name.
    Value(String, String),
    /// Replace the selection with the movers of these names.
    Select(Vec<String>),
    /// Remember a mover's world position.
    Keep(String),
    /// Remember every mesh point the renderer was last given.
    KeepPoints,
    /// Check something, and count it against the run when it does not hold.
    Expect(Check),
    /// Print the frame times since the last lap under this label, or just
    /// start timing afresh when there is none.
    Lap(Option<String>),
    /// Remember the window's colour at a viewport fraction, under a name.
    Sample(String, f32, f32),
    /// Print the selection and the time.
    Report,
    /// Save the window to a PPM file.
    Save(String),
}

/// Steps per `drag` when the line gives none.
const DRAG_STEPS: u32 = 12;

/// Parses a script into one step per frame.
pub fn parse(text: &str) -> Result<Vec<Step>, String> {
    let mut steps = Vec::new();
    // Names and the text they stand for, longest name first so that `$AB`
    // is never read as `$A` followed by a B.
    let mut names: Vec<(String, String)> = Vec::new();
    for (index, raw) in text.lines().enumerate() {
        let mut line = raw.split('#').next().unwrap_or("").trim().to_string();
        if line.is_empty() {
            continue;
        }
        for (name, value) in &names {
            line = line.replace(&format!("${name}"), value);
        }
        let words: Vec<&str> = line.split_whitespace().collect();
        if let [name, "=", value @ ..] = words.as_slice() {
            names.retain(|(known, _)| known != name);
            names.push((name.to_string(), value.join(" ")));
            names.sort_by_key(|(name, _)| std::cmp::Reverse(name.len()));
            continue;
        }
        parse_line(&line, &mut steps)
            .map_err(|why| format!("line {}: {why}: {line}", index + 1))?;
    }
    Ok(steps)
}

fn parse_line(line: &str, steps: &mut Vec<Step>) -> Result<(), String> {
    let words: Vec<&str> = line.split_whitespace().collect();
    let numbers = |from: usize, count: usize| -> Result<Vec<f32>, String> {
        (from..from + count)
            .map(|i| {
                words
                    .get(i)
                    .ok_or("too few numbers")?
                    .parse::<f32>()
                    .map_err(|_| "not a number".to_string())
            })
            .collect()
    };
    let modifiers = |from: usize| -> Result<Modifiers, String> {
        let mut held = Modifiers::default();
        for word in words.iter().skip(from) {
            match *word {
                "middle" => {}
                "shift" => held.shift = true,
                "ctrl" => held.ctrl = true,
                "alt" => held.alt = true,
                _ => return Err(format!("unknown modifier {word}")),
            }
        }
        Ok(held)
    };
    let middle = words.contains(&"middle");
    let pointer = |phase, x, y, modifiers| Step::Pointer {
        phase,
        x,
        y,
        modifiers,
        menu: false,
        middle,
    };
    let barrel = |phase, x, y| Step::Pointer {
        phase,
        x,
        y,
        modifiers: Modifiers::default(),
        menu: true,
        middle: false,
    };
    match words[0] {
        "wait" => {
            let frames: u32 = words
                .get(1)
                .ok_or("wait needs a frame count")?
                .parse()
                .map_err(|_| "bad frame count")?;
            steps.extend((0..frames).map(|_| Step::Wait));
        }
        "together" => {
            let count: u32 = words
                .get(1)
                .ok_or("together needs a step count")?
                .parse()
                .map_err(|_| "bad step count")?;
            steps.push(Step::Together(count));
        }
        "live" => match words.get(1) {
            Some(&"on") => steps.push(Step::Live(true)),
            Some(&"off") => steps.push(Step::Live(false)),
            _ => return Err("live needs on or off".into()),
        },
        "click" => {
            let p = numbers(1, 2)?;
            let held = modifiers(3)?;
            steps.push(pointer(PointerPhase::Down, p[0], p[1], held));
            steps.push(pointer(PointerPhase::Up, p[0], p[1], held));
            steps.push(Step::Wait);
        }
        "menu" => {
            // Opens the menu at the first point; lets go at the second, or
            // on the spot (which pins the menu open) when there is none.
            let from = numbers(1, 2)?;
            let to = if words.len() > 3 {
                numbers(3, 2)?
            } else {
                from.clone()
            };
            steps.push(barrel(PointerPhase::Down, from[0], from[1]));
            steps.push(Step::Wait);
            steps.push(barrel(PointerPhase::Move, to[0], to[1]));
            steps.push(Step::Wait);
            steps.push(barrel(PointerPhase::Up, to[0], to[1]));
            steps.push(Step::Wait);
        }
        "hover" => {
            let p = numbers(1, 2)?;
            steps.push(pointer(
                PointerPhase::Hover,
                p[0],
                p[1],
                Modifiers::default(),
            ));
        }
        "scroll" => {
            let p = numbers(1, 3)?;
            steps.push(pointer(
                PointerPhase::Hover,
                p[0],
                p[1],
                Modifiers::default(),
            ));
            steps.push(Step::Scroll(p[2]));
        }
        "drag" => {
            let p = numbers(1, 4)?;
            let (count, held) = match words.get(5).map(|w| w.parse::<u32>()) {
                Some(Ok(n)) => (n.max(1), modifiers(6)?),
                _ => (DRAG_STEPS, modifiers(5)?),
            };
            steps.push(pointer(PointerPhase::Down, p[0], p[1], held));
            for i in 1..=count {
                let t = i as f32 / count as f32;
                let (x, y) = (p[0] + (p[2] - p[0]) * t, p[1] + (p[3] - p[1]) * t);
                steps.push(pointer(PointerPhase::Move, x, y, held));
            }
            steps.push(pointer(PointerPhase::Up, p[2], p[3], held));
            steps.push(Step::Wait);
        }
        "press" | "move" | "release" => {
            let p = numbers(1, 2)?;
            let phase = match words[0] {
                "press" => PointerPhase::Down,
                "move" => PointerPhase::Move,
                _ => PointerPhase::Up,
            };
            steps.push(pointer(phase, p[0], p[1], modifiers(3)?));
        }
        "key" => {
            let chord = words.get(1).ok_or("key needs a chord")?;
            steps.push(Step::Key(chord_from(chord)?));
        }
        "keydown" => {
            let chord = words.get(1).ok_or("keydown needs a chord")?;
            steps.push(Step::KeyDown(chord_from(chord)?));
        }
        "keyup" => {
            let chord = chord_from(words.get(1).ok_or("keyup needs a key")?)?;
            steps.push(Step::KeyUp(chord.key));
        }
        "type" => {
            let text = words.get(1).ok_or("type needs text")?;
            steps.push(Step::Text(TextInput::Insert(text.to_string())));
            match words.get(2) {
                None => steps.push(Step::Text(TextInput::Submit)),
                Some(&"nosubmit") => {}
                Some(other) => return Err(format!("unknown option {other}")),
            }
        }
        "command" => steps.push(Step::Command(
            words.get(1).ok_or("command needs an id")?.to_string(),
        )),
        "workspace" => steps.push(Step::Command(format!(
            "workspace.{}",
            words.get(1).ok_or("workspace needs an id")?
        ))),
        "resize" => {
            let size: Vec<u32> = words
                .iter()
                .skip(1)
                .map(|w| w.parse::<u32>().map_err(|_| "bad size".to_string()))
                .collect::<Result<_, _>>()?;
            match size[..] {
                [w, h] if w > 0 && h > 0 => steps.push(Step::Resize(w, h)),
                _ => return Err("resize needs a width and a height".into()),
            }
        }
        "probe" => steps.push(Step::Probe(
            words.get(1).ok_or("probe needs a name")?.to_string(),
        )),
        "value" => match words[1..] {
            [prim, attribute] => steps.push(Step::Value(prim.into(), attribute.into())),
            _ => return Err("value needs a mover or prim path and an attribute".into()),
        },
        "select" => steps.push(Step::Select(
            words.iter().skip(1).map(|w| w.to_string()).collect(),
        )),
        "keep" if words.get(1) == Some(&"points") => steps.push(Step::KeepPoints),
        "keep" => steps.push(Step::Keep(
            words.get(1).ok_or("keep needs a name")?.to_string(),
        )),
        "expect" => steps.push(Step::Expect(expectation(&words[1..])?)),
        "lap" => steps.push(Step::Lap(words.get(1).map(|w| w.to_string()))),
        "sample" => {
            let name = words.get(1).ok_or("sample needs a name")?;
            let p = numbers(2, 2)?;
            steps.push(Step::Sample(name.to_string(), p[0], p[1]));
        }
        "report" => steps.push(Step::Report),
        "save" => steps.push(Step::Save(
            words.get(1).ok_or("save needs a file")?.to_string(),
        )),
        other => return Err(format!("unknown command {other}")),
    }
    Ok(())
}

fn expectation(words: &[&str]) -> Result<Check, String> {
    let number = |word: &str| {
        word.parse::<f64>()
            .map_err(|_| format!("{word} is not a number"))
    };
    match words {
        ["same", name, within] => Ok(Check::Same(name.to_string(), number(within)?)),
        ["moved", name, least] => Ok(Check::Moved(name.to_string(), number(least)?)),
        ["at", name, x, y, z, rest @ ..] if rest.len() <= 1 => Ok(Check::At {
            name: name.to_string(),
            position: [number(x)?, number(y)?, number(z)?],
            tolerance: match rest.first() {
                Some(word) => number(word)?,
                None => 1e-3,
            },
        }),
        ["value", prim, attribute, value, rest @ ..] if rest.len() <= 1 => Ok(Check::Value {
            prim: prim.to_string(),
            attribute: attribute.to_string(),
            value: number(value)?,
            tolerance: match rest.first() {
                Some(word) => number(word)?,
                None => 1e-3,
            },
        }),
        ["selected", names @ ..] => Ok(Check::Selected(
            names.iter().map(|n| n.to_string()).collect(),
        )),
        ["framed"] => Ok(Check::Framed),
        ["lap", below] => Ok(Check::Lap(number(below)?)),
        ["points", "moved", least] => Ok(Check::PointsMoved(number(least)?)),
        ["points", "same", within] => Ok(Check::PointsSame(number(within)?)),
        ["worst", below] => Ok(Check::Worst(number(below)?)),
        ["commit", "away"] => Ok(Check::CommitAway),
        ["keys", frames @ ..] => Ok(Check::Keys(
            frames.iter().map(|f| number(f)).collect::<Result<_, _>>()?,
        )),
        ["cached", count] => Ok(Check::Cached(number(count)? as usize)),
        ["warmed", least] => Ok(Check::Warmed(number(least)? as u64)),
        ["notice", words @ ..] => Ok(Check::Notice(words.iter().map(|w| w.to_string()).collect())),
        ["tool", id, words @ ..] if !words.is_empty() => Ok(Check::Tool(
            id.to_string(),
            words.iter().map(|w| w.to_string()).collect(),
        )),
        ["colour", name, x, y, how, rest @ ..] if rest.len() <= 1 => Ok(Check::Colour {
            name: name.to_string(),
            x: number(x)? as f32,
            y: number(y)? as f32,
            same: match *how {
                "same" => true,
                "differs" => false,
                other => return Err(format!("colour needs same or differs, not {other}")),
            },
            tolerance: match rest.first() {
                Some(word) => word
                    .parse::<u8>()
                    .map_err(|_| format!("{word} is not 0 to 255"))?,
                None => 8,
            },
        }),
        _ => {
            Err("expect needs same, moved, at, value, selected, framed, keys, colour or lap".into())
        }
    }
}

fn chord_from(text: &str) -> Result<KeyChord, String> {
    let mut parts: Vec<&str> = text.split('+').collect();
    let key = parts.pop().filter(|k| !k.is_empty()).ok_or("empty key")?;
    let mut chord = KeyChord::plain(&key.to_lowercase());
    for part in parts {
        match part {
            "shift" => chord.shift = true,
            "ctrl" => chord.ctrl = true,
            "alt" => chord.alt = true,
            _ => return Err(format!("unknown modifier {part}")),
        }
    }
    Ok(chord)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn commands_expand_to_one_step_a_frame() {
        let steps =
            parse("wait 2\nclick 0.5 0.25 shift # pick\n\nkey ctrl+z\nreport\nsave a.ppm").unwrap();
        assert_eq!(steps.len(), 2 + 3 + 3);
        assert_eq!(steps[0], Step::Wait);
        match &steps[2] {
            Step::Pointer {
                phase,
                x,
                y,
                modifiers,
                ..
            } => {
                assert_eq!((*phase, *x, *y), (PointerPhase::Down, 0.5, 0.25));
                assert!(modifiers.shift && !modifiers.ctrl);
            }
            other => panic!("{other:?}"),
        }
        assert_eq!(
            steps[5],
            Step::Key(KeyChord {
                ctrl: true,
                ..KeyChord::plain("z")
            })
        );
        assert_eq!(steps[6], Step::Report);
        assert_eq!(steps[7], Step::Save("a.ppm".into()));
    }

    #[test]
    fn a_drag_moves_in_steps_and_ends_where_it_was_asked() {
        let steps = parse("drag 0 0 1 0.5 4 alt").unwrap();
        assert_eq!(steps.len(), 1 + 4 + 1 + 1);
        let Step::Pointer {
            phase,
            x,
            y,
            modifiers,
            ..
        } = &steps[4]
        else {
            panic!()
        };
        assert_eq!((*phase, *x, *y), (PointerPhase::Move, 1.0, 0.5));
        assert!(modifiers.alt);
        assert!(matches!(
            steps[5],
            Step::Pointer {
                phase: PointerPhase::Up,
                ..
            }
        ));
    }

    #[test]
    fn commands_workspaces_and_setup_steps() {
        let steps = parse(
            "command gizmo.rotate\nworkspace rig.rig\nresize 800 600\nprobe L_Hand\nselect a b",
        )
        .unwrap();
        assert_eq!(
            steps,
            vec![
                Step::Command("gizmo.rotate".into()),
                Step::Command("workspace.rig.rig".into()),
                Step::Resize(800, 600),
                Step::Probe("L_Hand".into()),
                Step::Select(vec!["a".into(), "b".into()]),
            ]
        );
        assert_eq!(
            parse("type 1.5").unwrap(),
            vec![
                Step::Text(TextInput::Insert("1.5".into())),
                Step::Text(TextInput::Submit)
            ]
        );
        assert_eq!(parse("type x nosubmit").unwrap().len(), 1);
        assert_eq!(
            parse("value L_Arm avars:ikfk").unwrap(),
            vec![Step::Value("L_Arm".into(), "avars:ikfk".into())]
        );
        assert!(parse("value L_Arm").is_err());
        assert_eq!(
            parse("keep a\nexpect same a 0.01\nexpect moved a 5\nexpect framed").unwrap(),
            vec![
                Step::Keep("a".into()),
                Step::Expect(Check::Same("a".into(), 0.01)),
                Step::Expect(Check::Moved("a".into(), 5.0)),
                Step::Expect(Check::Framed),
            ]
        );
        assert_eq!(
            parse("expect value /A/B x 2\nexpect value c y 0.5 0.1\nexpect selected\nexpect selected a b").unwrap(),
            vec![
                Step::Expect(Check::Value {
                    prim: "/A/B".into(),
                    attribute: "x".into(),
                    value: 2.0,
                    tolerance: 1e-3
                }),
                Step::Expect(Check::Value {
                    prim: "c".into(),
                    attribute: "y".into(),
                    value: 0.5,
                    tolerance: 0.1
                }),
                Step::Expect(Check::Selected(Vec::new())),
                Step::Expect(Check::Selected(vec!["a".into(), "b".into()])),
            ]
        );
        assert_eq!(
            parse("expect at w 1 2 3\nexpect at w 1 2 3 0.5").unwrap(),
            vec![
                Step::Expect(Check::At {
                    name: "w".into(),
                    position: [1.0, 2.0, 3.0],
                    tolerance: 1e-3
                }),
                Step::Expect(Check::At {
                    name: "w".into(),
                    position: [1.0, 2.0, 3.0],
                    tolerance: 0.5
                }),
            ]
        );
        assert!(parse("expect at w 1 2").is_err());
        assert_eq!(
            parse("R = /A/Rig\nRig2 = $R/Two\nprobe $Rig2\nvalue $R/B x # the rig's").unwrap(),
            vec![
                Step::Probe("/A/Rig/Two".into()),
                Step::Value("/A/Rig/B".into(), "x".into()),
            ]
        );
        for bad in [
            "expect",
            "expect same a",
            "expect moved a x",
            "expect value a b",
            "keep",
        ] {
            assert!(parse(bad).is_err(), "{bad}");
        }
        let wheel = parse("scroll 0.1 0.3 -3").unwrap();
        assert!(matches!(
            wheel[0],
            Step::Pointer {
                phase: PointerPhase::Hover,
                ..
            }
        ));
        assert_eq!(wheel[1], Step::Scroll(-3.0));
        assert!(parse("scroll 0.1 0.3").is_err());
        assert!(parse("resize 800").is_err());
        assert!(parse("resize 0 10").is_err());
    }

    #[test]
    fn a_menu_is_the_right_button_held_from_one_point_to_another() {
        let steps = parse("menu 0.5 0.5 0.5 0.4\nmenu 0.2 0.3").unwrap();
        let held: Vec<(PointerPhase, f32, f32, bool)> = steps
            .iter()
            .filter_map(|step| match step {
                Step::Pointer {
                    phase, x, y, menu, ..
                } => Some((*phase, *x, *y, *menu)),
                _ => None,
            })
            .collect();
        assert_eq!(
            held,
            vec![
                (PointerPhase::Down, 0.5, 0.5, true),
                (PointerPhase::Move, 0.5, 0.4, true),
                (PointerPhase::Up, 0.5, 0.4, true),
                (PointerPhase::Down, 0.2, 0.3, true),
                (PointerPhase::Move, 0.2, 0.3, true),
                (PointerPhase::Up, 0.2, 0.3, true),
            ]
        );
        assert!(parse("menu 0.5").is_err());
    }

    #[test]
    fn a_hand_sends_several_samples_a_frame_and_does_not_wait() {
        assert_eq!(
            parse("live on\ntogether 2\nlive off\nkeep points\nexpect points moved 1\nexpect points same 0.5").unwrap(),
            vec![
                Step::Live(true),
                Step::Together(2),
                Step::Live(false),
                Step::KeepPoints,
                Step::Expect(Check::PointsMoved(1.0)),
                Step::Expect(Check::PointsSame(0.5)),
            ]
        );
        assert!(parse("live").is_err());
        assert!(parse("together").is_err());
    }

    #[test]
    fn mistakes_name_their_line() {
        assert!(parse("wait 1\nclick 0.5")
            .unwrap_err()
            .starts_with("line 2"));
        assert!(parse("jump").unwrap_err().contains("unknown command"));
        assert!(parse("key shift+").is_err());
    }
}
