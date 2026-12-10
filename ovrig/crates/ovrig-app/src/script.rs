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
//! click 0.5 0.4 shift     # ... with Shift held (shift, ctrl, alt)
//! drag 0.2 0.2 0.6 0.7    # press, move in 12 steps, release
//! drag 0.2 0.2 0.6 0.7 30 # ... in 30 steps
//! hover 0.5 0.5           # move without a button
//! menu 0.5 0.5 0.5 0.4    # right button: open the pie menu, let go on a wedge
//! menu 0.5 0.5            # ... let go on the spot, which pins the menu open
//! key p                   # a key chord: p, shift+p, ctrl+z, space, escape
//! type 12.5               # text into the open field, then Enter
//! type 12.5 nosubmit      # ... without Enter
//! command gizmo.rotate    # a tool or menu command, as its hotkey or menu item runs it
//! workspace rig.rig       # the workspace ring's item: command workspace.rig.rig
//! resize 1200 700         # ask the window system for a new size
//! report                  # print the selection and the time
//! probe L_Hand            # print a mover's world position
//! select L_Hand R_Hand    # set the selection by mover name (setup, not input)
//! save shot.ppm           # save the window as the presenter shows it
//! ```
//!
//! The window closes after the last step and the shell prints what each
//! `report` saw.

use ovrig_input::{KeyChord, TextInput};
use ovrig_types::{Modifiers, PointerPhase};

/// One frame's worth of a script.
#[derive(Clone, Debug, PartialEq)]
pub enum Step {
    /// Nothing; a frame goes by.
    Wait,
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
    },
    /// A key chord.
    Key(KeyChord),
    /// Text for the open field.
    Text(TextInput),
    /// A tool or menu command by id.
    Command(String),
    /// A new window size to ask for.
    Resize(u32, u32),
    /// Print a mover's world position.
    Probe(String),
    /// Replace the selection with the movers of these names.
    Select(Vec<String>),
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
    for (index, raw) in text.lines().enumerate() {
        let line = raw.split('#').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        parse_line(line, &mut steps).map_err(|why| format!("line {}: {why}: {line}", index + 1))?;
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
                "shift" => held.shift = true,
                "ctrl" => held.ctrl = true,
                "alt" => held.alt = true,
                _ => return Err(format!("unknown modifier {word}")),
            }
        }
        Ok(held)
    };
    let pointer = |phase, x, y, modifiers| Step::Pointer {
        phase,
        x,
        y,
        modifiers,
        menu: false,
    };
    let barrel = |phase, x, y| Step::Pointer {
        phase,
        x,
        y,
        modifiers: Modifiers::default(),
        menu: true,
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
        "key" => {
            let chord = words.get(1).ok_or("key needs a chord")?;
            steps.push(Step::Key(chord_from(chord)?));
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
        "select" => steps.push(Step::Select(
            words.iter().skip(1).map(|w| w.to_string()).collect(),
        )),
        "report" => steps.push(Step::Report),
        "save" => steps.push(Step::Save(
            words.get(1).ok_or("save needs a file")?.to_string(),
        )),
        other => return Err(format!("unknown command {other}")),
    }
    Ok(())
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
    fn mistakes_name_their_line() {
        assert!(parse("wait 1\nclick 0.5")
            .unwrap_err()
            .starts_with("line 2"));
        assert!(parse("jump").unwrap_err().contains("unknown command"));
        assert!(parse("key shift+").is_err());
    }
}
