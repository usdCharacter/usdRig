//! Animation layers.
//!
//! A rig's animation layers are scene data: `RigExecAnimLayer` prims under
//! one stack prim beneath the rig root, top layer first, each holding one
//! `RigExecFloatMathMover` per avar it animates. RigExec blends them live,
//! so the viewport always shows the mix. The tool reads them through
//! [`Scene::anim_layers`].
//!
//! In Animate the stack of the rig the selection belongs to (or the first
//! rig with one) is drawn at the bottom left of the viewport, top layer at
//! the top. Each row shows the layer's colour, name, blend (R for replace,
//! C for combine), its Mute, Solo and Lock switches and its influence bar,
//! with a diamond when the influence is keyed. A tap on the name makes the
//! layer active; a tap on a switch flips it as one undo step. Mute and solo
//! also switch the layers' movers on or off (`inputs:enabled`), so the mix
//! follows: a muted layer is off, and while any unmuted layer is soloed
//! only soloed layers play. A drag along the influence bar previews the
//! influence and writes it on release as one undo step, keyed at the
//! current frame when the influence is keyed; Shift drags ten times finer
//! and Escape drops the preview. The marking menu's Layers ring picks the
//! active layer, flips the active layer's switches and hides the stack.
//!
//! Still to come: keys from the gizmo and the avar HUD landing on the
//! active layer, adding, duplicating, reordering, deleting and merging
//! layers, saving the active layer in the stack's customData, renaming,
//! colours and blend changes, and the graph editor's active-layer view.
//!
//! Replaces: animLayerModel, animLayerMath, animLayerScrub, animLayersUI, mungLadder.

use crate::{Tool, ToolContext, ToolInfo};
use ovrig_core::{Command, Session, Transaction};
use ovrig_input::Gesture;
use ovrig_overlay::{layers, theme, MenuItem};
use ovrig_scene::Scene;
use ovrig_types::draw::DrawList;
use ovrig_types::{AnimBlend, AnimLayer, PathId, Rect, Result, Rgba, Vec2};
use ovrig_viewport::Viewport;
use std::collections::HashMap;

/// The tool's catalogue entry.
pub const INFO: ToolInfo = ToolInfo {
    id: "anim_layers",
    name: "Animation layers",
    workspaces: &["animate"],
    surface: "The rig's layer stack at the bottom left of the viewport; a Layers ring on the marking menu",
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
}

/// Whether a layer's movers play: a muted layer is off, and while any
/// unmuted layer of the stack is soloed only soloed layers play.
pub fn plays(stack: &[AnimLayer], layer: &AnimLayer) -> bool {
    let soloing = stack.iter().any(|l| l.solo && !l.mute);
    !layer.mute && (!soloing || layer.solo)
}

/// The last part of a prim's path.
fn name_of(scene: &dyn Scene, prim: PathId) -> String {
    let path = scene.path_text(prim).unwrap_or_default();
    path.rsplit('/').next().unwrap_or("layer").to_string()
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
    fine: bool,
}

/// The animation layers tool's state.
#[derive(Default)]
pub struct AnimLayers {
    stack: Vec<AnimLayer>,
    names: Vec<String>,
    /// Active layers chosen here, by stack.
    active: HashMap<PathId, PathId>,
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
            _ => all.first().map(|l| l.rig),
        };
        let stack = rig.and_then(|r| all.iter().find(|l| l.rig == r).map(|l| l.stack));
        self.stack = all.into_iter().filter(|l| Some(l.stack) == stack).collect();
        if let Some(chosen) = stack.and_then(|s| self.active.get(&s).copied()) {
            if self.stack.iter().any(|l| l.layer == chosen) {
                for l in &mut self.stack {
                    l.active = l.layer == chosen;
                }
            }
        }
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

    fn make_active(&mut self, index: usize) {
        let Some(layer) = self.stack.get(index) else {
            return;
        };
        let (stack, chosen) = (layer.stack, layer.layer);
        self.active.insert(stack, chosen);
        for l in &mut self.stack {
            l.active = l.layer == chosen;
        }
    }

    /// The stack panel, at the bottom left of the pane.
    pub fn panel(&self, pane: Rect) -> Rect {
        let height = ROW * self.stack.len() as f32;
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
        if self.stack.is_empty() || !panel.contains(p) {
            return None;
        }
        let index = (((p.y - panel.min.y) / ROW) as usize).min(self.stack.len() - 1);
        let x = p.x - panel.min.x;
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

    fn draw_stack(&self, list: &mut DrawList, pane: Rect) {
        let panel = self.panel(pane);
        list.rect(panel, 6.0, theme::PANEL, theme::LINE, LAYER);
        for (i, layer) in self.stack.iter().enumerate() {
            let y = panel.min.y + i as f32 * ROW;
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
        let pixels = if drag.fine {
            INFLUENCE_PIXELS * 10.0
        } else {
            INFLUENCE_PIXELS
        };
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
        if !Self::on(session) || self.stack.is_empty() {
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
        if let Some(i) = self.active_index() {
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
        vec![MenuItem::submenu("anim_layers", "Layers", items)]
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
            if let Ok(index) = index.parse::<usize>() {
                self.make_active(index);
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
                    self.make_active(i);
                    Ok(true)
                }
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
                        fine: modifiers.shift,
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
        if self.stack.is_empty() {
            return Ok(());
        }
        let pane = ctx.view.rect;
        self.draw_stack(&mut viewport.editor_overlay, pane);
        viewport.claims.push(self.panel(pane));
        Ok(())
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
        Vec2::new(panel.min.x + x, panel.min.y + (row as f32 + 0.5) * ROW)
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
        assert_eq!(tool.active_index(), Some(0));
        drawn(&mut tool, &mut r);
        assert_eq!(tool.active_index(), Some(0));
        let menu = tool.menu_items(&r.session);
        let labels: Vec<_> = menu[0].children.iter().map(|i| i.label.as_str()).collect();
        assert!(labels.contains(&"● Polish"));
        assert!(labels.contains(&"Mute Polish"));
        assert!(tool
            .on_command(&mut ctx(&mut r), "anim_layers.active.1")
            .unwrap());
        assert_eq!(tool.active_index(), Some(1));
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
