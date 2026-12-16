//! Animation layers.
//!
//! A rig's animation layers are scene data: `RigExecAnimLayer` prims under
//! one stack prim beneath the rig root, top layer first, each holding one
//! `RigExecFloatMathMover` per avar it animates. RigExec blends them live,
//! so the viewport always shows the mix. The tool reads them through
//! [`Scene::anim_layers`].
//!
//! In Animate the stack of the rig the selection belongs to (or the first
//! rig with one, or the first rig) is drawn at the bottom left of the
//! viewport, top layer at the top, under a header with four buttons: +
//! adds a layer above the active one and makes it active, - removes the
//! active layer, and the two arrows move it up and down the stack. A rig
//! with no layers shows the header alone, and its first layer makes the
//! stack. Each row shows the layer's colour, name, blend (R for replace,
//! C for combine), its Mute, Solo and Lock switches and its influence bar,
//! with a diamond when the influence is keyed. A tap on the name makes the
//! layer active, which the stack keeps; a tap on the blend letter changes
//! the blend; a tap on a switch flips it. Each is one undo step.
//!
//! While a rig has layers, a key on one of its controls' avars goes to the
//! active layer, wherever the key comes from: the scene solves the value
//! the layer needs for the stack to show the pose that was set, and
//! refuses the key when no value can (`ovrig_edit_anim_layer`). Mute and solo
//! also switch the layers' movers on or off (`inputs:enabled`), so the mix
//! follows: a muted layer is off, and while any unmuted layer is soloed
//! only soloed layers play. A drag along the influence bar previews the
//! influence and writes it on release as one undo step, keyed at the
//! current frame when the influence is keyed; Shift drags ten times faster
//! and Ctrl ten times finer, as the usdview plugin's field did, and Escape
//! drops the preview. The marking menu's Anim Layers ring picks the
//! active layer, adds, removes and moves layers, flips the active layer's
//! blend and switches and hides the stack.
//!
//! A tap on a layer's swatch gives it the next colour of the palette. The
//! Anim Layers ring also renames the active layer (a field opens over the
//! panel; Enter takes the name, which is the layer's displayName, so its
//! path stays), duplicates it above itself, and merges it down: the layer
//! below takes what the two show together at every frame, becomes a
//! replace layer at full influence, and the merged layer goes.
//!
//! Replaces: animLayerModel, animLayerMath, animLayerScrub, animLayersUI, mungLadder.

use crate::{Tool, ToolContext, ToolInfo};
use ovrig_core::{Command, Session, Transaction};
use ovrig_input::{Gesture, TextInput};
use ovrig_overlay::{layers, theme, MenuItem, TextField, TextOutcome};
use ovrig_scene::Scene;
use ovrig_types::draw::DrawList;
use ovrig_types::{AnimBlend, AnimLayer, AnimLayerEdit, PathId, Rect, Result, Rgba, Vec2};
use ovrig_viewport::Viewport;

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "anim_layers",
    name: "Animation layers",
    workspaces: &["animate"],
    surface: "The rig's layer stack at the bottom left of the viewport; an Anim Layers ring on the marking menu",
    milestone: 3,
    replaces: "animLayerModel, animLayerMath, animLayerScrub, animLayersUI, mungLadder",
};

/// The tool.
pub fn tool() -> Box<dyn Tool> {
    Box::new(AnimLayers::default())
}

/// Height of one layer row, in pixels.
pub const ROW: f32 = 24.0;
/// Width of the stack panel, in pixels.
pub const WIDTH: f32 = 300.0;
/// Gap between the panel and the viewport's edges, in pixels.
pub const MARGIN: f32 = 16.0;
/// Pixels of drag for the influence to go from 0 to 1.
pub const INFLUENCE_PIXELS: f32 = 200.0;

const LAYER: u32 = layers::HUD;
const SWITCH: f32 = 20.0;
const BLEND_X: f32 = 118.0;
const MUTE_X: f32 = 150.0;
const BAR_X: f32 = 226.0;
const BAR_WIDTH: f32 = 64.0;
const DIM: Rgba = Rgba::new(0.55, 0.56, 0.6, 1.0);
const BAR: Rgba = Rgba::new(1.0, 1.0, 1.0, 0.12);
const ON: Rgba = Rgba::new(0.95, 0.62, 0.18, 0.85);

/// One of a layer's three switches.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Switch {
    /// `rigExec:mute`.
    Mute,
    /// `rigExec:solo`.
    Solo,
    /// `rigExec:lock`.
    Lock,
}

impl Switch {
    const ALL: [Switch; 3] = [Switch::Mute, Switch::Solo, Switch::Lock];

    fn attribute(self) -> &'static str {
        match self {
            Switch::Mute => "mute",
            Switch::Solo => "solo",
            Switch::Lock => "lock",
        }
    }

    fn letter(self) -> &'static str {
        match self {
            Switch::Mute => "M",
            Switch::Solo => "S",
            Switch::Lock => "L",
        }
    }

    fn get(self, layer: &AnimLayer) -> bool {
        match self {
            Switch::Mute => layer.mute,
            Switch::Solo => layer.solo,
            Switch::Lock => layer.lock,
        }
    }

    fn set(self, layer: &mut AnimLayer, on: bool) {
        match self {
            Switch::Mute => layer.mute = on,
            Switch::Solo => layer.solo = on,
            Switch::Lock => layer.lock = on,
        }
    }

    fn label(self, on: bool, name: &str) -> String {
        let verb = match (self, on) {
            (Switch::Mute, true) => "Mute",
            (Switch::Mute, false) => "Unmute",
            (Switch::Solo, true) => "Solo",
            (Switch::Solo, false) => "Unsolo",
            (Switch::Lock, true) => "Lock",
            (Switch::Lock, false) => "Unlock",
        };
        format!("{verb} {name}")
    }
}

/// What is under a point of the stack panel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Part {
    /// A layer's name: a tap makes it active.
    Name(usize),
    /// A layer's switch.
    Switch(usize, Switch),
    /// A layer's influence bar.
    Influence(usize),
    /// A layer's blend letter: a tap changes the blend.
    Blend(usize),
    /// A layer's colour swatch: a tap takes the next colour.
    Swatch(usize),
    /// A header button.
    Button(StackEdit),
    /// The header, off its buttons.
    Header,
}

/// A header button: an edit of the stack.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StackEdit {
    /// A new layer above the active one.
    Add,
    /// Removes the active layer.
    Remove,
    /// Moves the active layer up.
    Raise,
    /// Moves the active layer down.
    Lower,
}

impl StackEdit {
    /// The buttons, left to right.
    pub const ALL: [StackEdit; 4] = [
        StackEdit::Add,
        StackEdit::Remove,
        StackEdit::Raise,
        StackEdit::Lower,
    ];

    fn id(self) -> &'static str {
        match self {
            StackEdit::Add => "add",
            StackEdit::Remove => "remove",
            StackEdit::Raise => "raise",
            StackEdit::Lower => "lower",
        }
    }
}

/// Edits the stack as one undo step: a new layer on `rig`, or the active
/// layer of `stack` removed or moved.
pub fn edit_stack(
    scene: &mut dyn Scene,
    session: &mut Session,
    rig: PathId,
    stack: &[AnimLayer],
    what: StackEdit,
) -> Result<()> {
    let active = stack.iter().find(|l| l.active);
    let (target, edit, label) = match (what, active) {
        (StackEdit::Add, _) => (
            rig,
            AnimLayerEdit::Add {
                name: String::new(),
            },
            "Add layer".to_string(),
        ),
        (_, None) => return Ok(()),
        (StackEdit::Remove, Some(l)) => (
            l.layer,
            AnimLayerEdit::Remove,
            format!("Remove layer {}", name_of(scene, l.layer)),
        ),
        (StackEdit::Raise, Some(l)) => (
            l.layer,
            AnimLayerEdit::Raise,
            format!("Raise layer {}", name_of(scene, l.layer)),
        ),
        (StackEdit::Lower, Some(l)) => (
            l.layer,
            AnimLayerEdit::Lower,
            format!("Lower layer {}", name_of(scene, l.layer)),
        ),
    };
    commit(scene, session, target, edit, label)
}

fn commit(
    scene: &mut dyn Scene,
    session: &mut Session,
    target: PathId,
    edit: AnimLayerEdit,
    label: String,
) -> Result<()> {
    scene.apply(&Transaction {
        label: label.clone(),
        commands: vec![Command::AnimLayer { target, edit }],
    })?;
    session.history.record(label);
    Ok(())
}

/// Makes a layer the one keys go to, as one undo step.
pub fn set_active(scene: &mut dyn Scene, session: &mut Session, layer: &AnimLayer) -> Result<()> {
    if layer.active {
        return Ok(());
    }
    let label = format!("Active layer {}", name_of(scene, layer.layer));
    commit(scene, session, layer.layer, AnimLayerEdit::Activate, label)
}

/// Flips a layer's blend as one undo step.
pub fn flip_blend(scene: &mut dyn Scene, session: &mut Session, layer: &AnimLayer) -> Result<()> {
    let blend = match layer.blend {
        AnimBlend::Replace => AnimBlend::Combine,
        AnimBlend::Combine => AnimBlend::Replace,
    };
    let label = format!("{:?} layer {}", blend, name_of(scene, layer.layer));
    commit(
        scene,
        session,
        layer.layer,
        AnimLayerEdit::Blend(blend),
        label,
    )
}

/// Whether a layer's movers play: a muted layer is off, and while any
/// unmuted layer of the stack is soloed only soloed layers play.
pub fn plays(stack: &[AnimLayer], layer: &AnimLayer) -> bool {
    let soloing = stack.iter().any(|l| l.solo && !l.mute);
    !layer.mute && (!soloing || layer.solo)
}

/// The last part of a prim's path.
fn name_of(scene: &dyn Scene, prim: PathId) -> String {
    scene.display_name(prim)
}

/// The colours a tap on a layer's swatch steps through.
pub const COLORS: [&str; 8] = [
    "#5b8def", "#e8a33d", "#58b368", "#d95f6a", "#9b6fd6", "#3fb6b2", "#c9c14a", "#e27fbf",
];

fn hex(color: Rgba) -> String {
    let byte = |c: f32| (c.clamp(0.0, 1.0) * 255.0).round() as u8;
    format!(
        "#{:02x}{:02x}{:02x}",
        byte(color.r),
        byte(color.g),
        byte(color.b)
    )
}

/// Gives a layer the palette colour after its own, as one undo step.
pub fn next_color(scene: &mut dyn Scene, session: &mut Session, layer: &AnimLayer) -> Result<()> {
    let now = hex(layer.color);
    let at = COLORS.iter().position(|c| *c == now).map_or(0, |i| i + 1);
    let label = format!("Colour layer {}", name_of(scene, layer.layer));
    let edit = AnimLayerEdit::Color(COLORS[at % COLORS.len()].to_string());
    commit(scene, session, layer.layer, edit, label)
}

/// A property of a prim, by name.
fn property(scene: &mut dyn Scene, prim: PathId, name: &str) -> Result<PathId> {
    let path = scene.path_text(prim)?;
    scene.path_id(&format!("{path}.{name}"))
}

/// Flips a layer's switch as one undo step. Mute and solo also set every
/// layer's movers' `inputs:enabled`, so what plays matches the switches.
pub fn set_switch(
    scene: &mut dyn Scene,
    session: &mut Session,
    stack: &[AnimLayer],
    index: usize,
    switch: Switch,
    on: bool,
) -> Result<()> {
    let Some(layer) = stack.get(index) else {
        return Ok(());
    };
    let attribute = property(
        scene,
        layer.layer,
        &format!("rigExec:{}", switch.attribute()),
    )?;
    let mut commands = vec![Command::SetValues {
        attribute,
        time: f64::NAN,
        values: vec![if on { 1.0 } else { 0.0 }],
    }];
    if switch != Switch::Lock {
        let mut after = stack.to_vec();
        switch.set(&mut after[index], on);
        for l in &after {
            let enabled = if plays(&after, l) { 1.0 } else { 0.0 };
            for mover in scene.anim_layer_movers(l.layer) {
                commands.push(Command::SetValues {
                    attribute: property(scene, mover, "inputs:enabled")?,
                    time: f64::NAN,
                    values: vec![enabled],
                });
            }
        }
    }
    let label = switch.label(on, &name_of(scene, layer.layer));
    scene.apply(&Transaction {
        label: label.clone(),
        commands,
    })?;
    session.history.record(label);
    Ok(())
}

/// Writes a layer's influence as one undo step: keyed at the current time
/// when the influence is keyed, else its default.
pub fn set_influence(
    scene: &mut dyn Scene,
    session: &mut Session,
    layer: &AnimLayer,
    influence: f64,
) -> Result<()> {
    let attribute = property(scene, layer.layer, "rigExec:influence")?;
    let label = format!("Influence {}", name_of(scene, layer.layer));
    let time = if layer.keyed {
        session.time()
    } else {
        f64::NAN
    };
    scene.apply(&Transaction {
        label: label.clone(),
        commands: vec![Command::SetValues {
            attribute,
            time,
            values: vec![influence.clamp(0.0, 1.0)],
        }],
    })?;
    session.history.record(label);
    Ok(())
}

/// An influence drag in progress.
#[derive(Clone, Debug)]
struct Drag {
    index: usize,
    attribute: PathId,
    start_x: f32,
    start: f64,
    value: f64,
    // How much faster than a plain drag: Shift 10, Ctrl a tenth.
    scale: f32,
}

/// The animation layers tool's state.
#[derive(Default)]
pub struct AnimLayers {
    stack: Vec<AnimLayer>,
    names: Vec<String>,
    /// The rig the stack belongs to, or would.
    rig: Option<PathId>,
    /// The rename field, while it is open, and the layer it names.
    naming: Option<(PathId, TextField)>,
    drag: Option<Drag>,
    hidden: bool,
}

impl AnimLayers {
    fn on(session: &Session) -> bool {
        session.workspace == "animate"
    }

    /// Reads the stack of the rig the selection belongs to, else the first
    /// rig's stack.
    fn refresh(&mut self, scene: &mut dyn Scene, session: &Session) {
        let all = scene.anim_layers();
        let rig = session.selection.lead().and_then(|lead| {
            scene
                .rigs()
                .into_iter()
                .find(|rig| *rig == lead || scene.movers(*rig).iter().any(|m| m.prim == lead))
        });
        let rig = match rig {
            Some(rig) if all.iter().any(|l| l.rig == rig) => Some(rig),
            _ => all
                .first()
                .map(|l| l.rig)
                .or(rig)
                .or_else(|| scene.rigs().first().copied()),
        };
        self.rig = rig;
        let stack = rig.and_then(|r| all.iter().find(|l| l.rig == r).map(|l| l.stack));
        self.stack = all.into_iter().filter(|l| Some(l.stack) == stack).collect();
        self.names = self.stack.iter().map(|l| name_of(scene, l.layer)).collect();
        if let Some(drag) = &self.drag {
            if let Some(layer) = self.stack.get_mut(drag.index) {
                layer.influence = drag.value;
            }
        }
    }

    /// The stack on show, top layer first.
    pub fn stack(&self) -> &[AnimLayer] {
        &self.stack
    }

    /// The active layer's index.
    pub fn active_index(&self) -> Option<usize> {
        self.stack.iter().position(|l| l.active)
    }

    /// The stack panel, at the bottom left of the pane: the header, then
    /// a row a layer.
    pub fn panel(&self, pane: Rect) -> Rect {
        let height = ROW * (self.stack.len() + 1) as f32;
        Rect::from_xywh(
            pane.min.x + MARGIN,
            pane.max.y - MARGIN - height,
            WIDTH,
            height,
        )
    }

    /// What is under a window point.
    pub fn hit(&self, pane: Rect, p: Vec2) -> Option<Part> {
        let panel = self.panel(pane);
        if self.rig.is_none() || !panel.contains(p) {
            return None;
        }
        let row = ((p.y - panel.min.y) / ROW) as usize;
        if row == 0 {
            return Some(
                StackEdit::ALL
                    .into_iter()
                    .find(|b| Self::button(panel, *b).contains(p))
                    .map_or(Part::Header, Part::Button),
            );
        }
        let index = (row - 1).min(self.stack.len().saturating_sub(1));
        let x = p.x - panel.min.x;
        if (BLEND_X..MUTE_X - 4.0).contains(&x) {
            return Some(Part::Blend(index));
        }
        if x < 22.0 {
            return Some(Part::Swatch(index));
        }
        for (k, switch) in Switch::ALL.into_iter().enumerate() {
            let left = MUTE_X + k as f32 * (SWITCH + 4.0);
            if x >= left && x < left + SWITCH {
                return Some(Part::Switch(index, switch));
            }
        }
        if x >= BAR_X - 4.0 {
            return Some(Part::Influence(index));
        }
        Some(Part::Name(index))
    }

    /// A header button's rectangle.
    pub fn button(panel: Rect, button: StackEdit) -> Rect {
        let k = StackEdit::ALL
            .iter()
            .position(|b| *b == button)
            .unwrap_or(0);
        let left = panel.max.x - 8.0 - (4 - k) as f32 * (SWITCH + 4.0) + 4.0;
        Rect::from_xywh(left, panel.min.y + 3.0, SWITCH, ROW - 6.0)
    }

    /// Whether a header button does anything now.
    fn offers(&self, button: StackEdit) -> bool {
        let active = self.active_index();
        match button {
            StackEdit::Add => true,
            StackEdit::Remove => self.stack.len() > 1,
            StackEdit::Raise => active.is_some_and(|i| i > 0),
            StackEdit::Lower => active.is_some_and(|i| i + 1 < self.stack.len()),
        }
    }

    fn draw_stack(&self, list: &mut DrawList, pane: Rect) {
        let panel = self.panel(pane);
        list.rect(panel, 6.0, theme::PANEL, theme::LINE, LAYER);
        let title = Vec2::new(panel.min.x + 8.0, panel.min.y + 5.0);
        list.text(title, 13.0, DIM, "Layers", LAYER + 2);
        for button in StackEdit::ALL {
            let rect = Self::button(panel, button);
            list.rect(rect, 3.0, BAR, theme::NONE, LAYER + 2);
            let text = if self.offers(button) {
                theme::TEXT
            } else {
                DIM
            };
            let mid = Vec2::new(
                (rect.min.x + rect.max.x) / 2.0,
                (rect.min.y + rect.max.y) / 2.0,
            );
            let bar =
                |dx: f32, dy: f32| Rect::from_xywh(mid.x - dx, mid.y - dy, 2.0 * dx, 2.0 * dy);
            // Up is -1: the arrow's point is above its base.
            let arrow = |up: f32| {
                [
                    Vec2::new(mid.x, mid.y + 4.0 * up),
                    Vec2::new(mid.x + 4.5, mid.y - 3.0 * up),
                    Vec2::new(mid.x - 4.5, mid.y - 3.0 * up),
                ]
            };
            match button {
                StackEdit::Add => {
                    list.rect(bar(4.5, 1.0), 0.0, text, theme::NONE, LAYER + 3);
                    list.rect(bar(1.0, 4.5), 0.0, text, theme::NONE, LAYER + 3);
                }
                StackEdit::Remove => list.rect(bar(4.5, 1.0), 0.0, text, theme::NONE, LAYER + 3),
                StackEdit::Raise => list.polygon(&arrow(-1.0), text, theme::NONE, LAYER + 3),
                StackEdit::Lower => list.polygon(&arrow(1.0), text, theme::NONE, LAYER + 3),
            }
        }
        for (i, layer) in self.stack.iter().enumerate() {
            let y = panel.min.y + (i + 1) as f32 * ROW;
            if layer.active {
                let row = Rect::from_xywh(panel.min.x, y, WIDTH, ROW);
                let fill = Rgba::new(theme::ACTIVE.r, theme::ACTIVE.g, theme::ACTIVE.b, 0.18);
                list.rect(row, 4.0, fill, theme::NONE, LAYER + 1);
            }
            let swatch = Rect::from_xywh(panel.min.x + 8.0, y + 7.0, 10.0, 10.0);
            list.rect(swatch, 2.0, layer.color, theme::LINE, LAYER + 2);
            let text = if plays(&self.stack, layer) {
                theme::TEXT
            } else {
                DIM
            };
            let name = Vec2::new(panel.min.x + 24.0, y + 5.0);
            list.text(name, 13.0, text, &self.names[i], LAYER + 2);
            let blend = match layer.blend {
                AnimBlend::Replace => "R",
                AnimBlend::Combine => "C",
            };
            let at = Vec2::new(panel.min.x + 124.0, y + 5.0);
            list.text(at, 12.0, DIM, blend, LAYER + 2);
            for (k, switch) in Switch::ALL.into_iter().enumerate() {
                let left = panel.min.x + MUTE_X + k as f32 * (SWITCH + 4.0);
                let button = Rect::from_xywh(left, y + 3.0, SWITCH, ROW - 6.0);
                let fill = if switch.get(layer) { ON } else { BAR };
                list.rect(button, 3.0, fill, theme::NONE, LAYER + 2);
                let at = Vec2::new(left + 6.0, y + 5.0);
                list.text(at, 12.0, theme::TEXT, switch.letter(), LAYER + 3);
            }
            let bar = Rect::from_xywh(panel.min.x + BAR_X, y + 8.0, BAR_WIDTH, 8.0);
            list.rect(bar, 3.0, BAR, theme::NONE, LAYER + 2);
            let share = layer.influence.clamp(0.0, 1.0) as f32;
            let filled = Rect::from_xywh(bar.min.x, bar.min.y, BAR_WIDTH * share, 8.0);
            list.rect(filled, 3.0, layer.color, theme::NONE, LAYER + 3);
            if layer.keyed {
                let at = Vec2::new(bar.max.x + 2.0, y + 4.0);
                list.text(at, 11.0, ON, "◆", LAYER + 3);
            }
        }
    }

    fn preview(&mut self, scene: &mut dyn Scene, x: f32) {
        let Some(drag) = self.drag.as_mut() else {
            return;
        };
        let pixels = INFLUENCE_PIXELS / drag.scale;
        drag.value = (drag.start + f64::from((x - drag.start_x) / pixels)).clamp(0.0, 1.0);
        // A scene that cannot preview an influence still takes the value
        // on release; the bar shows the drag either way.
        let _ = scene.set_overrides(&[(drag.attribute, vec![drag.value])]);
        if let Some(layer) = self.stack.get_mut(drag.index) {
            layer.influence = drag.value;
        }
    }

    fn cancel(&mut self, scene: &mut dyn Scene) -> bool {
        if self.drag.take().is_some() {
            let _ = scene.set_overrides(&[]);
            return true;
        }
        false
    }
}

impl Tool for AnimLayers {
    fn info(&self) -> &ToolInfo {
        &INFO
    }

    fn menu_items(&self, session: &Session) -> Vec<MenuItem> {
        if !Self::on(session) || self.rig.is_none() {
            return Vec::new();
        }
        let mut items: Vec<MenuItem> = self
            .stack
            .iter()
            .enumerate()
            .map(|(i, l)| {
                let mark = if l.active { "● " } else { "" };
                MenuItem::new(
                    &format!("anim_layers.active.{i}"),
                    &format!("{mark}{}", self.names[i]),
                )
            })
            .collect();
        items.push(MenuItem::new("anim_layers.add", "Add layer"));
        if let Some(i) = self.active_index() {
            let name = &self.names[i];
            for (edit, label) in [
                (StackEdit::Remove, "Remove"),
                (StackEdit::Raise, "Raise"),
                (StackEdit::Lower, "Lower"),
            ] {
                if self.offers(edit) {
                    items.push(MenuItem::new(
                        &format!("anim_layers.{}", edit.id()),
                        &format!("{label} {name}"),
                    ));
                }
            }
            let blend = match self.stack[i].blend {
                AnimBlend::Replace => "Combine",
                AnimBlend::Combine => "Replace",
            };
            items.push(MenuItem::new(
                "anim_layers.blend",
                &format!("{blend} with {name}"),
            ));
            items.push(MenuItem::new(
                "anim_layers.rename",
                &format!("Rename {name}"),
            ));
            items.push(MenuItem::new(
                "anim_layers.duplicate",
                &format!("Duplicate {name}"),
            ));
            if i + 1 < self.stack.len() {
                items.push(MenuItem::new(
                    "anim_layers.merge_down",
                    &format!("Merge {name} down"),
                ));
            }
            for switch in Switch::ALL {
                let on = !switch.get(&self.stack[i]);
                items.push(MenuItem::new(
                    &format!("anim_layers.{}", switch.attribute()),
                    &switch.label(on, &self.names[i]),
                ));
            }
        }
        let toggle = if self.hidden {
            "Show layers"
        } else {
            "Hide layers"
        };
        items.push(MenuItem::new("anim_layers.toggle", toggle));
        vec![MenuItem::submenu("anim_layers", "Anim Layers", items)]
    }

    fn on_command(&mut self, ctx: &mut ToolContext<'_>, command: &str) -> Result<bool> {
        let Some(rest) = command.strip_prefix("anim_layers.") else {
            return Ok(false);
        };
        self.refresh(ctx.scene, ctx.session);
        if rest == "toggle" {
            self.hidden = !self.hidden;
            self.cancel(ctx.scene);
            return Ok(true);
        }
        if let Some(index) = rest.strip_prefix("active.") {
            if let Some(layer) = index.parse::<usize>().ok().and_then(|i| self.stack.get(i)) {
                set_active(ctx.scene, ctx.session, layer)?;
            }
            return Ok(true);
        }
        if let Some(edit) = StackEdit::ALL.into_iter().find(|e| e.id() == rest) {
            if let Some(rig) = self.rig {
                edit_stack(ctx.scene, ctx.session, rig, &self.stack, edit)?;
            }
            return Ok(true);
        }
        if rest == "blend" {
            if let Some(layer) = self.active_index().map(|i| &self.stack[i]) {
                flip_blend(ctx.scene, ctx.session, layer)?;
            }
            return Ok(true);
        }
        if rest == "rename" {
            if let Some(i) = self.active_index() {
                let field = TextField::new("Layer name", &self.names[i]);
                self.naming = Some((self.stack[i].layer, field));
            }
            return Ok(true);
        }
        if let Some((edit, verb)) = match rest {
            "duplicate" => Some((AnimLayerEdit::Duplicate, "Duplicate")),
            "merge_down" => Some((AnimLayerEdit::MergeDown, "Merge down")),
            _ => None,
        } {
            if let Some(i) = self.active_index() {
                let label = format!("{verb} layer {}", self.names[i]);
                commit(ctx.scene, ctx.session, self.stack[i].layer, edit, label)?;
            }
            return Ok(true);
        }
        let Some(switch) = Switch::ALL.into_iter().find(|s| s.attribute() == rest) else {
            return Ok(false);
        };
        if let Some(i) = self.active_index() {
            let on = !switch.get(&self.stack[i]);
            set_switch(ctx.scene, ctx.session, &self.stack, i, switch, on)?;
        }
        Ok(true)
    }

    fn on_gesture(&mut self, ctx: &mut ToolContext<'_>, gesture: &Gesture) -> Result<bool> {
        if !Self::on(ctx.session) || self.hidden {
            return Ok(false);
        }
        if self.drag.is_none() {
            self.refresh(ctx.scene, ctx.session);
        }
        let pane = ctx.view.rect;
        match gesture {
            Gesture::Tap { position, .. } => match self.hit(pane, *position) {
                Some(Part::Name(i)) => {
                    set_active(ctx.scene, ctx.session, &self.stack[i])?;
                    Ok(true)
                }
                Some(Part::Blend(i)) => {
                    flip_blend(ctx.scene, ctx.session, &self.stack[i])?;
                    Ok(true)
                }
                Some(Part::Swatch(i)) => {
                    next_color(ctx.scene, ctx.session, &self.stack[i])?;
                    Ok(true)
                }
                Some(Part::Button(edit)) => {
                    if let (Some(rig), true) = (self.rig, self.offers(edit)) {
                        edit_stack(ctx.scene, ctx.session, rig, &self.stack, edit)?;
                    }
                    Ok(true)
                }
                Some(Part::Header) => Ok(true),
                Some(Part::Switch(i, switch)) => {
                    let on = !switch.get(&self.stack[i]);
                    set_switch(ctx.scene, ctx.session, &self.stack, i, switch, on)?;
                    Ok(true)
                }
                Some(Part::Influence(_)) => Ok(true),
                None => Ok(false),
            },
            Gesture::DragBegin {
                point, modifiers, ..
            } => match self.hit(pane, point.position) {
                Some(Part::Influence(i)) => {
                    let layer = &self.stack[i];
                    let (start, layer_prim) = (layer.influence, layer.layer);
                    self.drag = Some(Drag {
                        index: i,
                        attribute: property(ctx.scene, layer_prim, "rigExec:influence")?,
                        start_x: point.position.x,
                        start,
                        value: start,
                        scale: match (modifiers.shift, modifiers.ctrl) {
                            (true, false) => 10.0,
                            (false, true) => 0.1,
                            _ => 1.0,
                        },
                    });
                    Ok(true)
                }
                // A drag that starts elsewhere on the panel does nothing,
                // rather than starting a marquee under it.
                Some(_) => Ok(true),
                None => Ok(false),
            },
            Gesture::Drag { point, .. } if self.drag.is_some() => {
                self.preview(ctx.scene, point.position.x);
                Ok(true)
            }
            Gesture::DragEnd { point, .. } if self.drag.is_some() => {
                self.preview(ctx.scene, point.position.x);
                let Some(drag) = self.drag.take() else {
                    return Ok(true);
                };
                let _ = ctx.scene.set_overrides(&[]);
                if let Some(layer) = self.stack.get(drag.index).cloned() {
                    if (drag.value - drag.start).abs() > 1e-9 {
                        set_influence(ctx.scene, ctx.session, &layer, drag.value)?;
                    }
                }
                Ok(true)
            }
            Gesture::Cancel => Ok(self.cancel(ctx.scene)),
            _ => Ok(false),
        }
    }

    fn draw(&mut self, ctx: &mut ToolContext<'_>, viewport: &mut Viewport) -> Result<()> {
        if !Self::on(ctx.session) || self.hidden {
            self.cancel(ctx.scene);
            return Ok(());
        }
        self.refresh(ctx.scene, ctx.session);
        if self.rig.is_none() {
            return Ok(());
        }
        let pane = ctx.view.rect;
        self.draw_stack(&mut viewport.editor_overlay, pane);
        let panel = self.panel(pane);
        if let Some((_, field)) = &self.naming {
            let origin = Vec2::new(panel.min.x, panel.min.y - 58.0);
            let layout = field.layout(origin, WIDTH);
            field.draw(&mut viewport.editor_overlay, &layout, LAYER + 6);
        }
        viewport.claims.push(panel);
        Ok(())
    }

    fn wants_text(&self) -> bool {
        self.naming.is_some()
    }

    fn on_text(&mut self, ctx: &mut ToolContext<'_>, input: &TextInput) -> Result<bool> {
        let Some((layer, field)) = self.naming.as_mut() else {
            return Ok(false);
        };
        let layer = *layer;
        match field.apply(input) {
            TextOutcome::Editing => {}
            TextOutcome::Cancelled => self.naming = None,
            TextOutcome::Submitted(name) => {
                self.naming = None;
                let label = format!("Rename layer {}", name_of(ctx.scene, layer));
                commit(
                    ctx.scene,
                    ctx.session,
                    layer,
                    AnimLayerEdit::Rename { name },
                    label,
                )?;
            }
        }
        Ok(true)
    }

    fn describe(&self) -> Option<String> {
        let names: Vec<String> = self
            .stack
            .iter()
            .zip(&self.names)
            .map(|(l, name)| {
                let blend = match l.blend {
                    AnimBlend::Replace => "R",
                    AnimBlend::Combine => "C",
                };
                let mark = if l.active { "*" } else { "" };
                format!("{mark}{}:{blend}:{}", name.replace(' ', "_"), l.movers)
            })
            .collect();
        let naming = if self.naming.is_some() { " naming" } else { "" };
        Some(format!(
            "layers={} [{}]{naming}",
            self.stack.len(),
            names.join(" ")
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_core::SelectMode;
    use ovrig_input::StrokePoint;
    use ovrig_render::NullRenderer;
    use ovrig_scene::NullScene;
    use ovrig_types::{Buttons, Modifiers, PointerDevice};
    use ovrig_viewport::ViewState;

    struct Rig {
        scene: NullScene,
        session: Session,
        view: ViewState,
    }

    fn rig() -> Rig {
        let scene = NullScene::new();
        let session = Session::new(scene.time_range());
        let view = ViewState {
            rect: Rect::from_xywh(0.0, 0.0, 800.0, 600.0),
            ..ViewState::default()
        };
        Rig {
            scene,
            session,
            view,
        }
    }

    fn ctx(r: &mut Rig) -> ToolContext<'_> {
        ToolContext {
            session: &mut r.session,
            scene: &mut r.scene,
            view: &r.view,
        }
    }

    fn drawn(tool: &mut AnimLayers, r: &mut Rig) -> Viewport {
        let mut viewport = Viewport::new(Box::new(NullRenderer::new(800, 600)), 800, 600);
        tool.draw(&mut ctx(r), &mut viewport).unwrap();
        viewport
    }

    /// The centre of a part of a row.
    fn at(tool: &AnimLayers, r: &Rig, row: usize, x: f32) -> Vec2 {
        let panel = tool.panel(r.view.rect);
        Vec2::new(panel.min.x + x, panel.min.y + (row as f32 + 1.5) * ROW)
    }

    fn switch_x(switch: Switch) -> f32 {
        let k = Switch::ALL.iter().position(|s| *s == switch).unwrap() as f32;
        MUTE_X + k * (SWITCH + 4.0) + SWITCH * 0.5
    }

    fn tap(position: Vec2) -> Gesture {
        Gesture::Tap {
            device: PointerDevice::Pen,
            position,
            modifiers: Modifiers::default(),
        }
    }

    fn point(position: Vec2) -> StrokePoint {
        StrokePoint {
            position,
            pressure: 0.5,
            tilt: Vec2::default(),
            contact_size: 0.0,
            time: 0.0,
        }
    }

    fn enabled(r: &mut Rig, mover: &str) -> f64 {
        let id = r.scene.path_id(&format!("{mover}.inputs:enabled")).unwrap();
        r.scene.attribute_value(id).unwrap()[0]
    }

    const POLISH_TX: &str = "/Rig/AnimLayers/Polish/Arm_L_hand_ctl__tx";
    const BASE_TX: &str = "/Rig/AnimLayers/Base/Root_ctl__tx";

    #[test]
    fn the_stack_is_drawn_top_first_with_the_bottom_layer_active() {
        let mut r = rig();
        let mut tool = AnimLayers::default();
        let viewport = drawn(&mut tool, &mut r);
        let names: Vec<_> = tool.names.clone();
        assert_eq!(names, ["Polish", "Base"]);
        assert_eq!(tool.active_index(), Some(1));
        assert_eq!(viewport.claims, [tool.panel(r.view.rect)]);
        assert!(!viewport.editor_overlay.prims.is_empty());
        // Other workspaces show nothing.
        r.session.workspace = "rig";
        let viewport = drawn(&mut tool, &mut r);
        assert!(viewport.claims.is_empty());
    }

    #[test]
    fn a_tap_on_a_name_makes_it_active_and_the_menu_follows() {
        let mut r = rig();
        let mut tool = AnimLayers::default();
        drawn(&mut tool, &mut r);
        let name = at(&tool, &r, 0, 40.0);
        assert!(tool.on_gesture(&mut ctx(&mut r), &tap(name)).unwrap());
        drawn(&mut tool, &mut r);
        assert_eq!(tool.active_index(), Some(0));
        let menu = tool.menu_items(&r.session);
        let labels: Vec<_> = menu[0].children.iter().map(|i| i.label.as_str()).collect();
        assert!(labels.contains(&"● Polish"));
        assert!(labels.contains(&"Mute Polish"));
        assert!(tool
            .on_command(&mut ctx(&mut r), "anim_layers.active.1")
            .unwrap());
        drawn(&mut tool, &mut r);
        assert_eq!(tool.active_index(), Some(1));
        r.scene.undo().unwrap();
        drawn(&mut tool, &mut r);
        assert_eq!(tool.active_index(), Some(0));
    }

    fn press(tool: &mut AnimLayers, r: &mut Rig, button: StackEdit) {
        let panel = tool.panel(r.view.rect);
        let rect = AnimLayers::button(panel, button);
        let middle = Vec2::new((rect.min.x + rect.max.x) / 2.0, rect.min.y + 6.0);
        assert!(tool.on_gesture(&mut ctx(r), &tap(middle)).unwrap());
        drawn(tool, r);
    }

    #[test]
    fn the_ring_renames_recolours_duplicates_and_merges_the_active_layer() {
        let mut r = rig();
        let mut tool = AnimLayers::default();
        drawn(&mut tool, &mut r);
        let top = at(&tool, &r, 0, 40.0);
        assert!(tool.on_gesture(&mut ctx(&mut r), &tap(top)).unwrap());
        drawn(&mut tool, &mut r);
        assert!(tool
            .on_command(&mut ctx(&mut r), "anim_layers.rename")
            .unwrap());
        assert!(tool.wants_text());
        for input in [TextInput::Insert(" 2".into()), TextInput::Submit] {
            assert!(tool.on_text(&mut ctx(&mut r), &input).unwrap());
        }
        drawn(&mut tool, &mut r);
        assert!(!tool.wants_text());
        assert_eq!(tool.names, ["Polish 2", "Base"]);
        let before = tool.stack()[0].color;
        let swatch = at(&tool, &r, 0, 12.0);
        assert!(tool.on_gesture(&mut ctx(&mut r), &tap(swatch)).unwrap());
        drawn(&mut tool, &mut r);
        assert_ne!(tool.stack()[0].color, before);
        assert_eq!(hex(tool.stack()[0].color), COLORS[2]);
        assert!(tool
            .on_command(&mut ctx(&mut r), "anim_layers.duplicate")
            .unwrap());
        drawn(&mut tool, &mut r);
        assert_eq!(tool.names, ["Polish 2 copy", "Polish 2", "Base"]);
        assert_eq!(tool.active_index(), Some(0));
        assert!(tool
            .on_command(&mut ctx(&mut r), "anim_layers.merge_down")
            .unwrap());
        drawn(&mut tool, &mut r);
        assert_eq!(tool.names, ["Polish 2", "Base"]);
        assert_eq!(tool.stack()[0].blend, AnimBlend::Replace);
        assert!(tool.describe().unwrap().contains("*Polish_2:R:1"));
    }

    #[test]
    fn the_header_adds_moves_and_removes_the_active_layer() {
        let mut r = rig();
        let mut tool = AnimLayers::default();
        drawn(&mut tool, &mut r);
        // Base, the bottom layer, is active: the new one goes above it.
        press(&mut tool, &mut r, StackEdit::Add);
        assert_eq!(tool.names, ["Polish", "Layer3", "Base"]);
        assert_eq!(tool.active_index(), Some(1));
        assert_eq!(tool.stack()[1].blend, AnimBlend::Combine);
        press(&mut tool, &mut r, StackEdit::Raise);
        assert_eq!(tool.names, ["Layer3", "Polish", "Base"]);
        // Already on top: the button does nothing.
        press(&mut tool, &mut r, StackEdit::Raise);
        assert_eq!(tool.names, ["Layer3", "Polish", "Base"]);
        press(&mut tool, &mut r, StackEdit::Lower);
        assert_eq!(tool.names, ["Polish", "Layer3", "Base"]);
        let blend = at(&tool, &r, 1, BLEND_X + 8.0);
        assert!(tool.on_gesture(&mut ctx(&mut r), &tap(blend)).unwrap());
        drawn(&mut tool, &mut r);
        assert_eq!(tool.stack()[1].blend, AnimBlend::Replace);
        press(&mut tool, &mut r, StackEdit::Remove);
        assert_eq!(tool.names, ["Polish", "Base"]);
        assert_eq!(tool.active_index(), Some(1));
        r.scene.undo().unwrap();
        drawn(&mut tool, &mut r);
        assert_eq!(tool.names, ["Polish", "Layer3", "Base"]);
        assert_eq!(tool.active_index(), Some(1));
        assert!(tool.describe().unwrap().contains("*Layer3:R:0"));
    }

    #[test]
    fn mute_and_solo_switch_the_movers_and_undo_as_one_step() {
        let mut r = rig();
        let mut tool = AnimLayers::default();
        drawn(&mut tool, &mut r);
        let mute = at(&tool, &r, 0, switch_x(Switch::Mute));
        assert!(tool.on_gesture(&mut ctx(&mut r), &tap(mute)).unwrap());
        drawn(&mut tool, &mut r);
        assert!(tool.stack()[0].mute);
        assert_eq!(enabled(&mut r, POLISH_TX), 0.0);
        assert_eq!(enabled(&mut r, BASE_TX), 1.0);
        assert_eq!(r.session.history.undo_depth(), 1);

        // Soloing Base leaves only Base playing; soloing muted Polish
        // would not silence Base.
        let solo = at(&tool, &r, 1, switch_x(Switch::Solo));
        tool.on_gesture(&mut ctx(&mut r), &tap(solo)).unwrap();
        drawn(&mut tool, &mut r);
        assert!(tool.stack()[1].solo);
        assert_eq!(enabled(&mut r, BASE_TX), 1.0);
        assert_eq!(enabled(&mut r, POLISH_TX), 0.0);

        r.scene.undo().unwrap();
        r.scene.undo().unwrap();
        drawn(&mut tool, &mut r);
        assert!(!tool.stack()[0].mute && !tool.stack()[1].solo);
        assert_eq!(enabled(&mut r, POLISH_TX), 1.0);

        // Lock writes only the lock.
        let lock = at(&tool, &r, 0, switch_x(Switch::Lock));
        tool.on_gesture(&mut ctx(&mut r), &tap(lock)).unwrap();
        drawn(&mut tool, &mut r);
        assert!(tool.stack()[0].lock);
        assert_eq!(enabled(&mut r, POLISH_TX), 1.0);
    }

    #[test]
    fn plays_follows_mute_then_solo() {
        let mut r = rig();
        let mut stack = r.scene.anim_layers();
        assert!(stack.iter().all(|l| plays(&stack, l)));
        stack[0].solo = true;
        assert!(plays(&stack, &stack[0]) && !plays(&stack, &stack[1]));
        stack[0].mute = true;
        // A muted solo silences nothing else.
        assert!(!plays(&stack, &stack[0]) && plays(&stack, &stack[1]));
    }

    #[test]
    fn dragging_the_influence_previews_then_writes_once() {
        let mut r = rig();
        let mut tool = AnimLayers::default();
        let hand = r.scene.path_id("/Rig/Arm_L/hand_ctl").unwrap();
        r.session.selection.apply(SelectMode::Replace, &[hand]);
        drawn(&mut tool, &mut r);
        let from = at(&tool, &r, 0, BAR_X + BAR_WIDTH * 0.5);
        let begin = Gesture::DragBegin {
            device: PointerDevice::Mouse,
            point: point(from),
            modifiers: Modifiers::default(),
            buttons: Buttons::default(),
        };
        assert!(tool.on_gesture(&mut ctx(&mut r), &begin).unwrap());
        let left = Vec2::new(from.x - INFLUENCE_PIXELS * 0.25, from.y);
        let moved = Gesture::Drag {
            device: PointerDevice::Mouse,
            point: point(left),
        };
        assert!(tool.on_gesture(&mut ctx(&mut r), &moved).unwrap());
        drawn(&mut tool, &mut r);
        assert!((tool.stack()[0].influence - 0.75).abs() < 1e-6);
        assert_eq!(r.session.history.undo_depth(), 0);
        let end = Gesture::DragEnd {
            device: PointerDevice::Mouse,
            point: point(left),
        };
        assert!(tool.on_gesture(&mut ctx(&mut r), &end).unwrap());
        assert_eq!(r.session.history.undo_depth(), 1);
        drawn(&mut tool, &mut r);
        assert!((tool.stack()[0].influence - 0.75).abs() < 1e-6);

        // Escape drops a preview.
        tool.on_gesture(&mut ctx(&mut r), &begin).unwrap();
        tool.on_gesture(&mut ctx(&mut r), &moved).unwrap();
        assert!(tool.on_gesture(&mut ctx(&mut r), &Gesture::Cancel).unwrap());
        drawn(&mut tool, &mut r);
        assert!((tool.stack()[0].influence - 0.75).abs() < 1e-6);
        assert_eq!(r.session.history.undo_depth(), 1);
    }

    #[test]
    fn a_drag_off_the_panel_is_left_alone() {
        let mut r = rig();
        let mut tool = AnimLayers::default();
        drawn(&mut tool, &mut r);
        let begin = Gesture::DragBegin {
            device: PointerDevice::Mouse,
            point: point(Vec2::new(400.0, 100.0)),
            modifiers: Modifiers::default(),
            buttons: Buttons::default(),
        };
        assert!(!tool.on_gesture(&mut ctx(&mut r), &begin).unwrap());
        assert!(!tool
            .on_gesture(&mut ctx(&mut r), &tap(Vec2::new(400.0, 100.0)))
            .unwrap());
    }
}
