//! The pie menu's icons.
//!
//! Each icon is a few strokes and fills in a box two units across, drawn
//! into the [`DrawList`] at any size, so the menu needs no image atlas. An
//! item's icon follows from its command id ([`Icon::for_command`]): a tool
//! names its commands and gets the right picture without saying so.

use ovrig_types::draw::DrawList;
use ovrig_types::{Rgba, Vec2};
use std::f32::consts::{PI, TAU};

/// What a menu item shows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Icon {
    /// A plain dot: a command with no picture of its own.
    Dot,
    /// Four arrows: translate.
    Move,
    /// A turning arrow: rotate.
    Rotate,
    /// A box growing out of a box: scale.
    Scale,
    /// A pointer: select.
    Select,
    /// A diamond: set a key.
    Key,
    /// A triangle: play.
    Play,
    /// A square: stop.
    Stop,
    /// A bar and a triangle: first or last frame.
    Skip,
    /// A closed loop: looping, cycling, resetting.
    Loop,
    /// A clock face: rate, timing, the profiler.
    Clock,
    /// Four tiles: workspaces.
    Tiles,
    /// A grid of dots: the picker.
    Picker,
    /// Two opposed arrows: a switch between two states.
    Switch,
    /// Three axes: a space, a pivot, an orientation.
    Axes,
    /// Sliders: avars.
    Sliders,
    /// Stacked sheets: layers.
    Layers,
    /// A curve through keys: the graph editor.
    Curve,
    /// A cross: delete, clear, mute.
    Cross,
    /// A plus: add, insert, create, bigger.
    Plus,
    /// A minus: smaller.
    Minus,
    /// Corner brackets: frame what matters.
    Frame,
    /// A lens: find.
    Search,
    /// Lines of text: a list, the exec stack.
    List,
    /// An eye: show, hide, solo.
    Eye,
    /// A padlock.
    Lock,
    /// Joined boxes: nodes, composition arcs.
    Nodes,
    /// A bulging patch: shapes and deformers.
    Shape,
    /// A magnet: snapping.
    Magnet,
    /// An arrow into a tray: save.
    Save,
    /// Three dots: the rest of a long menu.
    More,
    /// A bone between two joints: binding a mesh to transforms.
    Bone,
    /// A jagged line settling into a smooth one: relaxing.
    Relax,
    /// A sheet hanging from two pins: simulation.
    Cloth,
    /// A brush over a stroke: painting weights.
    Brush,
    /// A ball inside a dashed shell: a volume's falloff.
    Volume,
}

impl Icon {
    /// The icon for a command id, from the words in it. The last matching
    /// word wins, so `graph_editor.delete` is a cross and not a curve.
    pub fn for_command(id: &str) -> Icon {
        const WORDS: [(&str, Icon); 52] = [
            ("gizmo", Icon::Move),
            ("playback", Icon::Play),
            ("workspace", Icon::Tiles),
            ("picker", Icon::Picker),
            ("ikfk", Icon::Switch),
            ("space", Icon::Axes),
            ("avar", Icon::Sliders),
            ("layer", Icon::Layers),
            ("graph", Icon::Curve),
            ("exec", Icon::List),
            ("profiler", Icon::Clock),
            ("shape", Icon::Shape),
            ("deformer", Icon::Shape),
            ("noodles", Icon::Nodes),
            ("arc", Icon::Nodes),
            ("translate", Icon::Move),
            ("rotate", Icon::Rotate),
            ("scale", Icon::Scale),
            ("select", Icon::Select),
            ("snap", Icon::Magnet),
            ("pivot", Icon::Axes),
            ("orient", Icon::Axes),
            ("bigger", Icon::Plus),
            ("smaller", Icon::Minus),
            ("play", Icon::Play),
            ("key", Icon::Key),
            ("first", Icon::Skip),
            ("last", Icon::Skip),
            ("loop", Icon::Loop),
            ("rate", Icon::Clock),
            ("measure", Icon::Clock),
            ("samples", Icon::Clock),
            ("reset", Icon::Loop),
            ("switch", Icon::Switch),
            ("toggle", Icon::Eye),
            ("opaque", Icon::Eye),
            ("show", Icon::Eye),
            ("solo", Icon::Eye),
            ("firing", Icon::Eye),
            ("mute", Icon::Cross),
            ("lock", Icon::Lock),
            ("delete", Icon::Cross),
            ("clear", Icon::Cross),
            ("break", Icon::Cross),
            ("add", Icon::Plus),
            ("insert", Icon::Plus),
            ("create", Icon::Plus),
            ("expand", Icon::Plus),
            ("collapse", Icon::Minus),
            ("frame", Icon::Frame),
            ("find", Icon::Search),
            ("save", Icon::Save),
        ];
        if id == "more" {
            return Icon::More;
        }
        // The id's words, split at dots and underscores; a word matches a
        // table entry it starts with, so `layers` is `layer` and
        // `workspace` is not `space`.
        let mut found = Icon::Dot;
        for part in id.split(['.', '_']) {
            for (word, icon) in WORDS {
                // Showing and hiding say less than what is shown: a
                // panel's toggle keeps the panel's picture.
                let weak = matches!(word, "toggle" | "show") && found != Icon::Dot;
                if part.starts_with(word) && !weak {
                    found = icon;
                }
            }
        }
        found
    }

    /// Draws the icon centred on `at`, `size` pixels across.
    pub fn draw(self, list: &mut DrawList, at: Vec2, size: f32, colour: Rgba, layer: u32) {
        let s = size * 0.5;
        let p = |x: f32, y: f32| Vec2::new(at.x + x * s, at.y + y * s);
        let w = (size * 0.09).max(1.4);
        let none = Rgba::new(0.0, 0.0, 0.0, 0.0);
        let line = |list: &mut DrawList, points: &[Vec2]| list.polyline(points, w, colour, layer);
        match self {
            Icon::Dot => list.disc(at, s * 0.35, colour, layer),
            Icon::Move => {
                line(list, &[p(-0.9, 0.0), p(0.9, 0.0)]);
                line(list, &[p(0.0, -0.9), p(0.0, 0.9)]);
                line(list, &[p(-0.25, -0.6), p(0.0, -0.9), p(0.25, -0.6)]);
                line(list, &[p(-0.25, 0.6), p(0.0, 0.9), p(0.25, 0.6)]);
                line(list, &[p(-0.6, -0.25), p(-0.9, 0.0), p(-0.6, 0.25)]);
                line(list, &[p(0.6, -0.25), p(0.9, 0.0), p(0.6, 0.25)]);
            }
            Icon::Rotate | Icon::Loop => {
                let gap = if self == Icon::Rotate { 1.1 } else { 0.5 };
                line(list, &ring(at, s * 0.7, -PI * 0.5 + gap, TAU - gap));
                line(list, &[p(0.05, -0.98), p(0.5, -0.62), p(0.0, -0.3)]);
            }
            Icon::Scale => {
                line(
                    list,
                    &[
                        p(-0.85, -0.05),
                        p(-0.05, -0.05),
                        p(-0.05, 0.85),
                        p(-0.85, 0.85),
                        p(-0.85, -0.05),
                    ],
                );
                line(list, &[p(0.1, -0.2), p(0.85, -0.85)]);
                line(list, &[p(0.35, -0.85), p(0.85, -0.85), p(0.85, -0.35)]);
            }
            Icon::Select => {
                let arrow = [
                    p(-0.55, -0.9),
                    p(-0.55, 0.55),
                    p(-0.15, 0.2),
                    p(0.2, 0.9),
                    p(0.45, 0.78),
                    p(0.1, 0.1),
                    p(0.6, 0.1),
                ];
                list.polygon(&arrow, colour, none, layer);
            }
            Icon::Key => {
                list.polygon(
                    &[p(0.0, -0.9), p(0.7, 0.0), p(0.0, 0.9), p(-0.7, 0.0)],
                    colour,
                    none,
                    layer,
                );
            }
            Icon::Play => {
                list.polygon(
                    &[p(-0.55, -0.85), p(0.85, 0.0), p(-0.55, 0.85)],
                    colour,
                    none,
                    layer,
                );
            }
            Icon::Stop => {
                list.polygon(
                    &[p(-0.7, -0.7), p(0.7, -0.7), p(0.7, 0.7), p(-0.7, 0.7)],
                    colour,
                    none,
                    layer,
                );
            }
            Icon::Skip => {
                list.polygon(
                    &[p(-0.75, -0.8), p(0.45, 0.0), p(-0.75, 0.8)],
                    colour,
                    none,
                    layer,
                );
                line(list, &[p(0.7, -0.8), p(0.7, 0.8)]);
            }
            Icon::Clock => {
                line(list, &ring(at, s * 0.82, 0.0, TAU));
                line(list, &[p(0.0, -0.5), p(0.0, 0.0), p(0.38, 0.22)]);
            }
            Icon::Tiles => {
                for (x, y) in [(-0.85, -0.85), (0.1, -0.85), (-0.85, 0.1), (0.1, 0.1)] {
                    list.polygon(
                        &[
                            p(x, y),
                            p(x + 0.75, y),
                            p(x + 0.75, y + 0.75),
                            p(x, y + 0.75),
                        ],
                        colour,
                        none,
                        layer,
                    );
                }
            }
            Icon::Picker => {
                for y in [-0.65, 0.0, 0.65] {
                    for x in [-0.65, 0.0, 0.65] {
                        list.disc(p(x, y), s * 0.17, colour, layer);
                    }
                }
            }
            Icon::Switch => {
                line(list, &[p(-0.85, -0.4), p(0.85, -0.4)]);
                line(list, &[p(0.45, -0.8), p(0.85, -0.4), p(0.45, 0.0)]);
                line(list, &[p(0.85, 0.4), p(-0.85, 0.4)]);
                line(list, &[p(-0.45, 0.0), p(-0.85, 0.4), p(-0.45, 0.8)]);
            }
            Icon::Axes => {
                line(list, &[p(-0.2, 0.3), p(-0.2, -0.9)]);
                line(list, &[p(-0.2, 0.3), p(0.9, 0.3)]);
                line(list, &[p(-0.2, 0.3), p(-0.85, 0.9)]);
                list.disc(p(-0.2, 0.3), s * 0.16, colour, layer);
            }
            Icon::Sliders => {
                for (y, knob) in [(-0.6, 0.35), (0.0, -0.4), (0.6, 0.1)] {
                    line(list, &[p(-0.9, y), p(0.9, y)]);
                    list.disc(p(knob, y), s * 0.22, colour, layer);
                }
            }
            Icon::Layers => {
                list.polygon(
                    &[p(0.0, -0.85), p(0.9, -0.3), p(0.0, 0.25), p(-0.9, -0.3)],
                    colour,
                    none,
                    layer,
                );
                line(list, &[p(-0.9, 0.15), p(0.0, 0.7), p(0.9, 0.15)]);
                line(list, &[p(-0.9, 0.5), p(0.0, 1.0), p(0.9, 0.5)]);
            }
            Icon::Curve => {
                let curve: Vec<Vec2> = (0..=12)
                    .map(|i| {
                        let t = i as f32 / 12.0;
                        p(-0.9 + 1.8 * t, 0.7 * (t * PI * 1.5 + 0.6).cos())
                    })
                    .collect();
                line(list, &curve);
                list.disc(curve[2], s * 0.18, colour, layer);
                list.disc(curve[9], s * 0.18, colour, layer);
            }
            Icon::Cross => {
                line(list, &[p(-0.7, -0.7), p(0.7, 0.7)]);
                line(list, &[p(0.7, -0.7), p(-0.7, 0.7)]);
            }
            Icon::Plus => {
                line(list, &[p(-0.8, 0.0), p(0.8, 0.0)]);
                line(list, &[p(0.0, -0.8), p(0.0, 0.8)]);
            }
            Icon::Minus => line(list, &[p(-0.8, 0.0), p(0.8, 0.0)]),
            Icon::Frame => {
                for (x, y) in [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                    line(
                        list,
                        &[
                            p(x * 0.85, y * 0.4),
                            p(x * 0.85, y * 0.85),
                            p(x * 0.4, y * 0.85),
                        ],
                    );
                }
                list.disc(at, s * 0.2, colour, layer);
            }
            Icon::Search => {
                line(list, &ring(p(-0.2, -0.2), s * 0.55, 0.0, TAU));
                line(list, &[p(0.22, 0.22), p(0.85, 0.85)]);
            }
            Icon::List => {
                for y in [-0.6, 0.0, 0.6] {
                    list.disc(p(-0.75, y), s * 0.12, colour, layer);
                    line(list, &[p(-0.4, y), p(0.9, y)]);
                }
            }
            Icon::Eye => {
                let lid = |sign: f32| -> Vec<Vec2> {
                    (0..=10)
                        .map(|i| {
                            let t = i as f32 / 10.0;
                            p(-0.95 + 1.9 * t, sign * 0.6 * (t * PI).sin())
                        })
                        .collect()
                };
                line(list, &lid(-1.0));
                line(list, &lid(1.0));
                list.disc(at, s * 0.28, colour, layer);
            }
            Icon::Lock => {
                list.polygon(
                    &[
                        p(-0.65, -0.05),
                        p(0.65, -0.05),
                        p(0.65, 0.85),
                        p(-0.65, 0.85),
                    ],
                    colour,
                    none,
                    layer,
                );
                line(list, &ring(p(0.0, -0.1), s * 0.42, PI, TAU));
            }
            Icon::Nodes => {
                line(
                    list,
                    &[
                        p(-0.9, -0.8),
                        p(-0.2, -0.8),
                        p(-0.2, -0.2),
                        p(-0.9, -0.2),
                        p(-0.9, -0.8),
                    ],
                );
                line(
                    list,
                    &[
                        p(0.2, 0.2),
                        p(0.9, 0.2),
                        p(0.9, 0.8),
                        p(0.2, 0.8),
                        p(0.2, 0.2),
                    ],
                );
                line(
                    list,
                    &[p(-0.2, -0.5), p(0.05, -0.5), p(-0.05, 0.5), p(0.2, 0.5)],
                );
            }
            Icon::Shape => {
                let blob: Vec<Vec2> = (0..=16)
                    .map(|i| {
                        let a = i as f32 / 16.0 * TAU;
                        let r = 0.68 + 0.2 * (a * 3.0).cos();
                        p(r * a.cos(), r * a.sin())
                    })
                    .collect();
                line(list, &blob);
                list.disc(at, s * 0.16, colour, layer);
            }
            Icon::Magnet => {
                line(list, &ring(p(0.0, 0.1), s * 0.6, 0.0, PI));
                line(list, &[p(-0.6, 0.1), p(-0.6, -0.8)]);
                line(list, &[p(0.6, 0.1), p(0.6, -0.8)]);
                line(list, &[p(-0.85, -0.5), p(-0.35, -0.5)]);
                line(list, &[p(0.35, -0.5), p(0.85, -0.5)]);
            }
            Icon::Save => {
                line(list, &[p(0.0, -0.9), p(0.0, 0.3)]);
                line(list, &[p(-0.4, -0.1), p(0.0, 0.3), p(0.4, -0.1)]);
                line(
                    list,
                    &[p(-0.85, 0.3), p(-0.85, 0.85), p(0.85, 0.85), p(0.85, 0.3)],
                );
            }
            Icon::More => {
                for x in [-0.65, 0.0, 0.65] {
                    list.disc(p(x, 0.0), s * 0.18, colour, layer);
                }
            }
            Icon::Bone => {
                list.disc(p(-0.6, 0.6), s * 0.26, colour, layer);
                list.disc(p(0.6, -0.6), s * 0.26, colour, layer);
                line(
                    list,
                    &[
                        p(-0.6, 0.6),
                        p(-0.1, -0.35),
                        p(0.6, -0.6),
                        p(0.35, 0.1),
                        p(-0.6, 0.6),
                    ],
                );
            }
            Icon::Relax => {
                line(
                    list,
                    &[
                        p(-0.85, -0.25),
                        p(-0.55, -0.75),
                        p(-0.25, -0.2),
                        p(0.1, -0.8),
                        p(0.45, -0.25),
                        p(0.85, -0.7),
                    ],
                );
                let wave: Vec<Vec2> = (0..=12)
                    .map(|i| {
                        let t = i as f32 / 12.0;
                        p(-0.85 + 1.7 * t, 0.5 - 0.18 * (t * TAU).sin())
                    })
                    .collect();
                line(list, &wave);
            }
            Icon::Cloth => {
                list.disc(p(-0.7, -0.7), s * 0.16, colour, layer);
                list.disc(p(0.7, -0.7), s * 0.16, colour, layer);
                let sag = |drop: f32, half: f32| -> Vec<Vec2> {
                    (0..=10)
                        .map(|i| {
                            let t = i as f32 / 10.0 * 2.0 - 1.0;
                            p(t * half, -0.7 + drop * (1.0 - t * t))
                        })
                        .collect()
                };
                line(list, &sag(0.45, 0.7));
                line(list, &[p(-0.7, -0.7), p(-0.55, 0.8)]);
                line(list, &[p(0.7, -0.7), p(0.55, 0.8)]);
                let hem: Vec<Vec2> = (0..=8)
                    .map(|i| {
                        let t = i as f32 / 8.0;
                        p(-0.55 + 1.1 * t, 0.8 - 0.12 * (t * TAU * 1.5).sin().abs())
                    })
                    .collect();
                line(list, &hem);
            }
            Icon::Brush => {
                line(list, &[p(0.85, -0.85), p(0.05, -0.05)]);
                list.polygon(
                    &[p(0.2, -0.3), p(0.3, -0.2), p(-0.25, 0.45), p(-0.5, 0.2)],
                    colour,
                    none,
                    layer,
                );
                let stroke: Vec<Vec2> = (0..=8)
                    .map(|i| {
                        let t = i as f32 / 8.0;
                        p(-0.85 + 1.4 * t, 0.78 - 0.14 * (t * PI).sin())
                    })
                    .collect();
                line(list, &stroke);
            }
            Icon::Volume => {
                list.disc(at, s * 0.34, colour, layer);
                for k in 0..8 {
                    let a = k as f32 / 8.0 * TAU;
                    line(list, &ring(at, s * 0.82, a, TAU / 16.0));
                }
            }
        }
    }
}

/// Points round a circle from `start` over `sweep` radians, clockwise on
/// screen from the +x axis.
fn ring(centre: Vec2, radius: f32, start: f32, sweep: f32) -> Vec<Vec2> {
    let steps = ((sweep.abs() / TAU) * 24.0).ceil().max(4.0) as usize;
    (0..=steps)
        .map(|i| {
            let a = start + sweep * i as f32 / steps as f32;
            Vec2::new(centre.x + radius * a.cos(), centre.y + radius * a.sin())
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn commands_get_the_icon_of_their_last_word() {
        assert_eq!(Icon::for_command("gizmo.translate"), Icon::Move);
        assert_eq!(Icon::for_command("gizmo.rotate"), Icon::Rotate);
        assert_eq!(Icon::for_command("graph_editor.toggle"), Icon::Curve);
        assert_eq!(Icon::for_command("toggle"), Icon::Eye);
        assert_eq!(Icon::for_command("graph_editor.delete"), Icon::Cross);
        assert_eq!(Icon::for_command("graph_editor"), Icon::Curve);
        assert_eq!(Icon::for_command("playback.key"), Icon::Key);
        assert_eq!(Icon::for_command("ikfk.switch"), Icon::Switch);
        assert_eq!(Icon::for_command("space_switch.2"), Icon::Switch);
        assert_eq!(Icon::for_command("workspace.rig.rig"), Icon::Tiles);
        assert_eq!(Icon::for_command("more"), Icon::More);
        assert_eq!(Icon::for_command("unheard.of"), Icon::Dot);
    }

    #[test]
    fn every_icon_draws_inside_its_box() {
        let all = [
            Icon::Dot,
            Icon::Move,
            Icon::Rotate,
            Icon::Scale,
            Icon::Select,
            Icon::Key,
            Icon::Play,
            Icon::Stop,
            Icon::Skip,
            Icon::Loop,
            Icon::Clock,
            Icon::Tiles,
            Icon::Picker,
            Icon::Switch,
            Icon::Axes,
            Icon::Sliders,
            Icon::Layers,
            Icon::Curve,
            Icon::Cross,
            Icon::Plus,
            Icon::Minus,
            Icon::Frame,
            Icon::Search,
            Icon::List,
            Icon::Eye,
            Icon::Lock,
            Icon::Nodes,
            Icon::Shape,
            Icon::Magnet,
            Icon::Save,
            Icon::More,
            Icon::Bone,
            Icon::Relax,
            Icon::Cloth,
            Icon::Brush,
            Icon::Volume,
        ];
        for icon in all {
            let mut list = DrawList::default();
            icon.draw(
                &mut list,
                Vec2::new(100.0, 100.0),
                20.0,
                Rgba::new(1.0, 1.0, 1.0, 1.0),
                3,
            );
            assert!(!list.prims.is_empty(), "{icon:?} draws something");
            assert!(list.prims.iter().all(|p| p.layer == 3));
            for xy in list.points.chunks(2) {
                assert!(
                    (xy[0] - 100.0).abs() <= 11.0 && (xy[1] - 100.0).abs() <= 11.0,
                    "{icon:?} at {xy:?}"
                );
            }
        }
    }
}
