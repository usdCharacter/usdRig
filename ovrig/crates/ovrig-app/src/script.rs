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
//! key p                   # a key chord: p, shift+p, ctrl+z, space, escape
//! report                  # print the selection and the time
//! save shot.ppm           # save the window as the presenter shows it
//! ```
//!
//! The window closes after the last step and the shell prints what each
//! `report` saw.

use ovrig_input::KeyChord;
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
    },
    /// A key chord.
    Key(KeyChord),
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
    fn mistakes_name_their_line() {
        assert!(parse("wait 1\nclick 0.5")
            .unwrap_err()
            .starts_with("line 2"));
        assert!(parse("jump").unwrap_err().contains("unknown command"));
        assert!(parse("key shift+").is_err());
    }
}
