//! The weight heat mesh: a field drawn on the mesh it is over.
//!
//! The mesh is a copy in a layer of its own the renderer adds beside the
//! stage ([`Renderer::set_heat`]), so the stage is never written to. It
//! has no material and a colour a point, which a renderer shades as vertex
//! colour, or a colour a face, each flat to its edges, which is how a
//! mesh's subsets are drawn. Its points are the mesh's own as the newest pose moved them,
//! scaled about the eye by a hair so it stands in front of the mesh it
//! copies without moving on screen.
//!
//! What it shows is [`Session::heat`]: a tool sets the colours and bumps
//! the stamp, and the copy follows on the next frame. Colours are sent
//! only when the stamp changes and points only with a new pose, so a
//! field that is not being painted costs a frame nothing.

use ovrig_core::Session;
use ovrig_render::{Renderer, HEAT_ROOT};
use ovrig_scene::Scene;
use ovrig_types::math::Vec3;
use ovrig_types::{Matrix4, PathId, Result};
use std::collections::{HashMap, HashSet};

/// How far the copy is brought forward, as a fraction of its distance from
/// the eye.
const FORWARD: f64 = 0.0005;

#[derive(Debug, Default)]
pub(crate) struct HeatMesh {
    /// The mesh the attached layer copies, whether its colours are one a
    /// face, and how many points and colours it has.
    attached: Option<(PathId, bool, usize, usize)>,
    /// The copy and the layer's root, as the renderer knows them.
    prims: Option<(PathId, PathId)>,
    /// The stamp of the colours the copy shows.
    stamp: Option<u64>,
    /// The copy has the mesh's points as they were last posed.
    posed: bool,
    /// The eye the copy was last brought forward to.
    eye: Option<Vec3>,
}

/// The copy scaled about the eye: where it is on screen, a hair nearer.
fn forward(eye: Vec3) -> Matrix4 {
    let s = 1.0 - FORWARD;
    let mut m = [0.0; 16];
    m[0] = s;
    m[5] = s;
    m[10] = s;
    m[15] = 1.0;
    for k in 0..3 {
        m[12 + k] = eye[k] * (1.0 - s);
    }
    m
}

/// What a frame shows, for the copy to follow.
pub(crate) struct Shown<'a> {
    /// Each mesh's points as last posed.
    pub(crate) points: &'a HashMap<PathId, Vec<f32>>,
    /// A new pose was published this frame.
    pub(crate) fresh: bool,
    /// Where the camera is.
    pub(crate) eye: Vec3,
}

impl HeatMesh {
    /// Brings the copy in line with [`Session::heat`]. A renderer or
    /// scene that fails here turns the heat off and the frame goes on.
    pub(crate) fn update(
        &mut self,
        scene: &mut dyn Scene,
        session: &mut Session,
        renderer: &mut dyn Renderer,
        bound: &mut HashSet<PathId>,
        shown: Shown<'_>,
    ) {
        if let Err(error) = self.advance(scene, session, renderer, bound, shown) {
            eprintln!("ovrig: weight heat: {error}");
            session.heat = None;
            let _ = self.detach(renderer);
        }
    }

    /// Whether a copy is attached.
    pub(crate) fn shown(&self) -> bool {
        self.attached.is_some()
    }

    fn detach(&mut self, renderer: &mut dyn Renderer) -> Result<()> {
        if self.attached.take().is_some() {
            self.stamp = None;
            self.posed = false;
            self.eye = None;
            renderer.set_heat(None)?;
        }
        Ok(())
    }

    fn advance(
        &mut self,
        scene: &mut dyn Scene,
        session: &mut Session,
        renderer: &mut dyn Renderer,
        bound: &mut HashSet<PathId>,
        shown: Shown<'_>,
    ) -> Result<()> {
        let Shown { points, fresh, eye } = shown;
        let workspace = session.workspace;
        let Some(heat) = session.heat.as_ref().filter(|h| h.workspace == workspace) else {
            return self.detach(renderer);
        };
        if self.attached.map(|(mesh, per_face, ..)| (mesh, per_face))
            != Some((heat.mesh, heat.per_face))
        {
            self.detach(renderer)?;
            let Some((layer, count, colors)) = scene.heat_layer(heat.mesh, heat.per_face) else {
                return Ok(());
            };
            renderer.set_heat(Some(&layer))?;
            let mut new = Vec::new();
            let mut id = |path: String| -> Result<PathId> {
                let id = scene.path_id(&path)?;
                if bound.insert(id) {
                    new.push((id, path));
                }
                Ok(id)
            };
            let prims = (id(format!("{HEAT_ROOT}/mesh"))?, id(HEAT_ROOT.to_string())?);
            if !new.is_empty() {
                renderer.bind_paths(&new)?;
            }
            self.prims = Some(prims);
            self.attached = Some((heat.mesh, heat.per_face, count as usize, colors as usize));
        }
        let (Some((mesh, _, count, colors)), Some((copy, root))) = (self.attached, self.prims)
        else {
            return Ok(());
        };
        if self.eye != Some(eye) {
            renderer.write_xforms(&[(root, forward(eye))])?;
            self.eye = Some(eye);
        }
        if fresh || !self.posed {
            if let Some(posed) = points.get(&mesh).filter(|p| p.len() == count * 3) {
                renderer.write_points(&[(copy, posed.as_slice())])?;
                self.posed = true;
            }
        }
        if self.stamp != Some(heat.stamp) && heat.colors.len() == colors * 3 {
            renderer.write_colors(&[(copy, heat.colors.as_slice())])?;
            self.stamp = Some(heat.stamp);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_core::Heat;
    use ovrig_render::NullRenderer;
    use ovrig_scene::{NullScene, DEMO_POINTS};

    #[test]
    fn the_copy_comes_with_the_field_follows_its_stamp_and_goes_with_it() {
        let mut scene = NullScene::new();
        let mut session = Session::new(scene.time_range());
        let mut renderer = NullRenderer::new(64, 64);
        let mut bound = HashSet::new();
        let mut heat = HeatMesh::default();
        let mesh = scene.path_id("/Model/Body").unwrap();
        let points = HashMap::from([(mesh, vec![0.0; DEMO_POINTS * 3])]);
        let eye = [0.0, 0.0, 10.0];
        let mut step = |session: &mut Session, renderer: &mut NullRenderer, fresh: bool| {
            let shown = Shown {
                points: &points,
                fresh,
                eye,
            };
            heat.update(&mut scene, session, renderer, &mut bound, shown);
            heat.shown()
        };
        assert!(!step(&mut session, &mut renderer, true));
        assert!(!renderer.heat, "nothing asked, nothing attached");

        session.heat = Some(Heat {
            mesh,
            colors: vec![0.5; DEMO_POINTS * 3],
            per_face: false,
            stamp: 1,
            workspace: session.workspace,
        });
        assert!(step(&mut session, &mut renderer, false));
        assert!(renderer.heat);
        assert_eq!(renderer.writes, (1, 1, 1));
        // The same field again costs the renderer nothing.
        assert!(step(&mut session, &mut renderer, false));
        assert_eq!(renderer.writes, (1, 1, 1));
        // A stroke bumps the stamp: the colours go, the points do not.
        let field = session.heat.as_mut().unwrap();
        field.colors[0] = 1.0;
        field.stamp = 2;
        step(&mut session, &mut renderer, false);
        assert_eq!(renderer.writes, (2, 1, 1));
        assert_eq!(renderer.colors[0], 1.0);
        // A new pose moves the copy with the mesh.
        step(&mut session, &mut renderer, true);
        assert_eq!(renderer.writes, (2, 2, 1));

        session.heat = None;
        assert!(!step(&mut session, &mut renderer, false));
        assert!(!renderer.heat);
    }

    #[test]
    fn the_copy_is_scaled_about_the_eye_so_it_stays_where_it_is_on_screen() {
        let eye = [3.0, 4.0, 5.0];
        let m = forward(eye);
        let p = [1.0, 2.0, -6.0];
        let moved = [
            p[0] * m[0] + m[12],
            p[1] * m[5] + m[13],
            p[2] * m[10] + m[14],
        ];
        let ray = |q: [f64; 3]| ovrig_types::math::normalize(ovrig_types::math::sub(q, eye));
        let (a, b) = (ray(p), ray(moved));
        assert!(
            (0..3).all(|k| (a[k] - b[k]).abs() < 1e-9),
            "on the same ray"
        );
        let near = |q: [f64; 3]| ovrig_types::math::length(ovrig_types::math::sub(q, eye));
        assert!(near(moved) < near(p), "and nearer");
    }
}
