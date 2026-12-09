//! The timeline, the one pane beside the viewport.
//!
//! The timeline scrubs and plays the session's time and shows lanes under
//! the ruler: keys for the selection, the frame cache strip, animation
//! layers and, when docked, the graph editor. It draws with the same overlay
//! primitives as the viewport, into its own draw list.

use ovrig_core::Session;
use ovrig_input::Gesture;
use ovrig_overlay::{theme, DrawList};
use ovrig_types::{FrameState, Rect, Rgba, Vec2};

/// A lane under the ruler.
#[derive(Clone, Debug, PartialEq)]
pub enum Lane {
    /// Key ticks for the selection.
    Keys(Vec<f64>),
    /// Evaluation cache state per frame.
    CacheStrip(Vec<FrameState>),
    /// One animation layer's keys, with its name and weight.
    AnimLayer {
        /// Layer name.
        name: String,
        /// 0..1.
        weight: f32,
        /// Key times.
        keys: Vec<f64>,
    },
    /// The graph editor docked as a lane (curves drawn by the tool).
    GraphEditor,
}

/// The timeline pane.
#[derive(Clone, Debug)]
pub struct Timeline {
    /// Pane rectangle in window pixels.
    pub rect: Rect,
    /// Lanes, top to bottom.
    pub lanes: Vec<Lane>,
    scrubbing: bool,
}

const RULER: f32 = 22.0;
const LANE: f32 = 16.0;

impl Timeline {
    /// A timeline in `rect` with no lanes.
    pub fn new(rect: Rect) -> Timeline {
        Timeline {
            rect,
            lanes: Vec::new(),
            scrubbing: false,
        }
    }

    /// Frame under an x position.
    pub fn frame_at(&self, session: &Session, x: f32) -> f64 {
        let range = session.range;
        let t = ((x - self.rect.min.x) / self.rect.width().max(1.0)).clamp(0.0, 1.0) as f64;
        (range.start + t * (range.end - range.start)).round()
    }

    /// X position of a frame.
    pub fn x_at(&self, session: &Session, frame: f64) -> f32 {
        let range = session.range;
        let span = (range.end - range.start).max(1.0);
        self.rect.min.x + ((frame - range.start) / span) as f32 * self.rect.width()
    }

    /// Handles a gesture; returns true when the timeline consumed it.
    /// Dragging anywhere on the timeline scrubs; a tap jumps.
    pub fn handle(&mut self, gesture: &Gesture, session: &mut Session) -> bool {
        match gesture {
            Gesture::Tap { position, .. } if self.rect.contains(*position) => {
                session.set_time(self.frame_at(session, position.x));
                true
            }
            Gesture::DragBegin { point, .. } if self.rect.contains(point.position) => {
                self.scrubbing = true;
                session.playing = false;
                session.set_time(self.frame_at(session, point.position.x));
                true
            }
            Gesture::Drag { point, .. } if self.scrubbing => {
                session.set_time(self.frame_at(session, point.position.x));
                true
            }
            Gesture::DragEnd { .. } if self.scrubbing => {
                self.scrubbing = false;
                true
            }
            _ => false,
        }
    }

    /// Draws the ruler, lanes and playhead.
    pub fn draw(&self, session: &Session, list: &mut DrawList) {
        list.rect(self.rect, 0.0, theme::PANEL, theme::LINE, 0);
        let range = session.range;
        let step = if range.end - range.start > 200.0 {
            24.0
        } else {
            6.0
        };
        let mut frame = (range.start / step).ceil() * step;
        while frame <= range.end {
            let x = self.x_at(session, frame);
            list.polyline(
                &[
                    Vec2::new(x, self.rect.min.y),
                    Vec2::new(x, self.rect.min.y + 6.0),
                ],
                1.0,
                theme::LINE,
                1,
            );
            list.text(
                Vec2::new(x + 2.0, self.rect.min.y + 6.0),
                10.0,
                theme::TEXT,
                &format!("{frame}"),
                1,
            );
            frame += step;
        }
        let mut y = self.rect.min.y + RULER;
        for lane in &self.lanes {
            match lane {
                Lane::Keys(keys) | Lane::AnimLayer { keys, .. } => {
                    for key in keys {
                        let x = self.x_at(session, *key);
                        list.rect(
                            Rect::from_xywh(x - 2.0, y + 3.0, 4.0, LANE - 6.0),
                            1.0,
                            theme::TEXT,
                            theme::NONE,
                            2,
                        );
                    }
                    if let Lane::AnimLayer { name, .. } = lane {
                        list.text(
                            Vec2::new(self.rect.min.x + 4.0, y),
                            10.0,
                            theme::TEXT,
                            name,
                            2,
                        );
                    }
                }
                Lane::CacheStrip(states) => {
                    let width = self.rect.width() / states.len().max(1) as f32;
                    for (i, state) in states.iter().enumerate() {
                        let color = match state {
                            FrameState::Empty => continue,
                            FrameState::Pending => Rgba::new(0.9, 0.8, 0.2, 0.8),
                            FrameState::Cached => Rgba::new(0.3, 0.8, 0.4, 0.8),
                            FrameState::Stale => Rgba::new(0.8, 0.3, 0.3, 0.8),
                        };
                        list.rect(
                            Rect::from_xywh(
                                self.rect.min.x + i as f32 * width,
                                y + 6.0,
                                width,
                                4.0,
                            ),
                            0.0,
                            color,
                            theme::NONE,
                            2,
                        );
                    }
                }
                Lane::GraphEditor => {}
            }
            y += LANE;
        }
        let x = self.x_at(session, session.time());
        list.polyline(
            &[Vec2::new(x, self.rect.min.y), Vec2::new(x, self.rect.max.y)],
            2.0,
            theme::ACTIVE,
            3,
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_input::StrokePoint;
    use ovrig_types::{Modifiers, PointerDevice, TimeRange};

    fn point(x: f32) -> StrokePoint {
        StrokePoint {
            position: Vec2::new(x, 610.0),
            pressure: 1.0,
            tilt: Vec2::default(),
            contact_size: 0.0,
            time: 0.0,
        }
    }

    #[test]
    fn scrub_follows_the_pen_and_stops_playback() {
        let mut session = Session::new(TimeRange {
            start: 1.0,
            end: 101.0,
            fps: 24.0,
        });
        session.playing = true;
        let mut timeline = Timeline::new(Rect::from_xywh(0.0, 600.0, 1000.0, 80.0));
        assert!(timeline.handle(
            &Gesture::DragBegin {
                device: PointerDevice::Pen,
                point: point(500.0),
                modifiers: Modifiers::default(),
                buttons: Default::default(),
            },
            &mut session
        ));
        assert!(!session.playing);
        assert_eq!(session.time(), 51.0);
        timeline.handle(
            &Gesture::Drag {
                device: PointerDevice::Pen,
                point: point(1000.0),
            },
            &mut session,
        );
        assert_eq!(session.time(), 101.0);
        assert!(timeline.handle(
            &Gesture::DragEnd {
                device: PointerDevice::Pen,
                point: point(1000.0)
            },
            &mut session
        ));
        assert!(!timeline.handle(
            &Gesture::Drag {
                device: PointerDevice::Pen,
                point: point(10.0)
            },
            &mut session
        ));
    }

    #[test]
    fn taps_outside_are_ignored_and_draw_has_a_playhead() {
        let mut session = Session::new(TimeRange::default());
        let mut timeline = Timeline::new(Rect::from_xywh(0.0, 600.0, 1000.0, 80.0));
        let tap = Gesture::Tap {
            device: PointerDevice::Touch,
            position: Vec2::new(10.0, 10.0),
            modifiers: Modifiers::default(),
        };
        assert!(!timeline.handle(&tap, &mut session));
        timeline.lanes.push(Lane::Keys(vec![1.0, 12.0, 24.0]));
        timeline
            .lanes
            .push(Lane::CacheStrip(vec![FrameState::Cached; 10]));
        let mut list = DrawList::default();
        timeline.draw(&session, &mut list);
        assert!(list.prims.iter().any(|p| p.stroke == theme::ACTIVE));
    }
}
