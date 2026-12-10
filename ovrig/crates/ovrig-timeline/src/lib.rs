//! The timeline, the one pane beside the viewport.
//!
//! The timeline scrubs and plays the session's time and shows lanes under
//! the ruler: keys for the selection, the frame cache strip, animation
//! layers and, when docked, the graph editor. Along its bottom runs the
//! range bar, read like Maya's range slider: the scene's range at the outer
//! ends, the playback range between two handles that a pen, a finger or the
//! mouse drags, and a drag in the middle slides the playback range whole.
//! It draws with the same overlay primitives as the viewport, into its own
//! draw list.
//!
//! Replaces: timelineModel, timelineUI, timelineKeysModel, timelineKeysUI,
//! cacheStripModel, cacheStripPanel, cacheStripUI, cacheTimelineOverlay,
//! playbackDriver.

use ovrig_core::Session;
use ovrig_input::Gesture;
use ovrig_overlay::{theme, DrawList};
use ovrig_types::{FrameState, Rect, Rgba, Vec2};

/// A lane under the ruler.
#[derive(Clone, Debug, PartialEq)]
pub enum Lane {
    /// Key ticks for the selection.
    Keys(Vec<f64>),
    /// Evaluation cache state per frame of the scene's range, first frame
    /// first.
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

/// What a drag on the timeline is doing.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Drag {
    Scrub,
    RangeStart,
    RangeEnd,
    /// Slides the playback range; the offset from its start, in frames.
    RangeSlide(f64),
}

/// Measures the frame rate playback actually reaches.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Meter {
    last: Option<(f64, f64)>,
    interval: Option<f64>,
}

/// The timeline pane.
#[derive(Clone, Debug)]
pub struct Timeline {
    /// Pane rectangle in window pixels.
    pub rect: Rect,
    /// Lanes, top to bottom.
    pub lanes: Vec<Lane>,
    drag: Option<Drag>,
    meter: Meter,
}

/// Height of the ruler, pixels.
pub const RULER: f32 = 22.0;
/// Height of a lane, pixels.
pub const LANE: f32 = 16.0;
/// Height of the range bar, pixels.
pub const RANGE_BAR: f32 = 16.0;
/// How near a range handle a drag must start, pixels.
const HANDLE_REACH: f32 = 10.0;
/// Least spacing of ruler labels, pixels.
const LABEL_SPACING: f32 = 44.0;

/// Key tick colour: red, as in Maya and the usdview time slider.
pub const KEY: Rgba = Rgba::new(0.93, 0.33, 0.31, 1.0);
/// The dark edge around a key, which keeps it apart from the playhead.
pub const KEY_OUTLINE: Rgba = Rgba::new(0.08, 0.08, 0.08, 1.0);
/// Half the width of a key's diamond. Wider than the playhead, so a key
/// under it (where a key just set always is) still shows on both sides.
pub const KEY_REACH: f32 = 5.0;
/// Space kept clear at each end of the frame axis, so a key on the first
/// or the last frame is drawn whole instead of half off the pane.
pub const EDGE: f32 = 12.0;

/// The cache strip's colour for a frame state: cached green, evaluating
/// blue, stale red, not evaluated dark grey.
pub fn cache_colour(state: FrameState) -> Rgba {
    match state {
        FrameState::Cached => Rgba::new(0.3, 0.69, 0.31, 0.95),
        FrameState::Pending => Rgba::new(0.26, 0.65, 0.96, 0.95),
        FrameState::Stale => Rgba::new(0.94, 0.33, 0.31, 0.95),
        FrameState::Empty => Rgba::new(0.38, 0.38, 0.38, 0.95),
    }
}

/// A ruler step that keeps labels at least `min_pixels` apart.
pub fn ruler_step(frames: f64, width: f32, min_pixels: f32) -> f64 {
    let per_frame = width as f64 / frames.max(1.0);
    let mut magnitude = 1.0;
    loop {
        for step in [1.0, 2.0, 5.0] {
            if step * magnitude * per_frame >= min_pixels as f64 {
                return step * magnitude;
            }
        }
        magnitude *= 10.0;
        if magnitude > 1e9 {
            return magnitude;
        }
    }
}

impl Timeline {
    /// A timeline in `rect` with no lanes.
    pub fn new(rect: Rect) -> Timeline {
        Timeline {
            rect,
            lanes: Vec::new(),
            drag: None,
            meter: Meter::default(),
        }
    }

    /// Frame under an x position.
    pub fn frame_at(&self, session: &Session, x: f32) -> f64 {
        let range = session.range;
        let (left, width) = self.axis();
        let t = ((x - left) / width).clamp(0.0, 1.0) as f64;
        (range.start + t * (range.end - range.start)).round()
    }

    /// X position of a frame.
    pub fn x_at(&self, session: &Session, frame: f64) -> f32 {
        let range = session.range;
        let span = (range.end - range.start).max(1.0);
        let (left, width) = self.axis();
        left + ((frame - range.start) / span) as f32 * width
    }

    /// The frame axis: where the first frame sits, and the width to the
    /// last. It is inset from the pane by [`EDGE`] at both ends.
    fn axis(&self) -> (f32, f32) {
        let width = (self.rect.width() - 2.0 * EDGE).max(1.0);
        (self.rect.min.x + EDGE, width)
    }

    /// The range bar along the bottom.
    pub fn range_bar(&self) -> Rect {
        Rect {
            min: Vec2::new(self.rect.min.x, self.rect.max.y - RANGE_BAR),
            max: self.rect.max,
        }
    }

    /// The frame rate playback reached, measured over the last frames.
    pub fn measured_fps(&self) -> Option<f64> {
        self.meter.interval.filter(|i| *i > 0.0).map(|i| 1.0 / i)
    }

    /// Notes the time once per drawn frame, to measure playback.
    pub fn observe(&mut self, now: f64, session: &Session) {
        if !session.playing {
            self.meter = Meter::default();
            return;
        }
        let time = session.time();
        match self.meter.last {
            Some((_, last_time)) if last_time == time => {}
            Some((last_now, last_time)) => {
                let frames = (time - last_time).abs().max(1.0);
                let interval = (now - last_now) / frames;
                // Smoothed like the old usdview HUD's four-frame average.
                self.meter.interval = Some(match self.meter.interval {
                    Some(prev) => prev + (interval - prev) * 0.25,
                    None => interval,
                });
                self.meter.last = Some((now, time));
            }
            None => self.meter.last = Some((now, time)),
        }
    }

    fn grab(&self, session: &Session, p: Vec2) -> Drag {
        if !self.range_bar().contains(p) {
            return Drag::Scrub;
        }
        let (start, end) = session.play_range();
        let (xs, xe) = (self.x_at(session, start), self.x_at(session, end));
        let (ds, de) = ((p.x - xs).abs(), (p.x - xe).abs());
        if ds <= HANDLE_REACH || de <= HANDLE_REACH {
            if ds < de || (ds == de && p.x < xs) {
                Drag::RangeStart
            } else {
                Drag::RangeEnd
            }
        } else if p.x > xs && p.x < xe {
            Drag::RangeSlide(self.frame_at(session, p.x) - start)
        } else {
            Drag::Scrub
        }
    }

    fn apply_drag(&self, drag: Drag, session: &mut Session, x: f32) {
        let frame = self.frame_at(session, x);
        let (start, end) = session.play_range();
        match drag {
            Drag::Scrub => session.set_time(frame),
            Drag::RangeStart => session.set_play_range(frame.min(end), end),
            Drag::RangeEnd => session.set_play_range(start, frame.max(start)),
            Drag::RangeSlide(offset) => {
                let length = end - start;
                let range = session.range;
                let first =
                    (frame - offset).clamp(range.start, (range.end - length).max(range.start));
                session.set_play_range(first, first + length);
            }
        }
    }

    /// Handles a gesture; returns true when the timeline consumed it.
    /// Dragging the ruler or lanes scrubs, a tap jumps; on the range bar a
    /// drag moves a playback-range handle or slides the range.
    pub fn handle(&mut self, gesture: &Gesture, session: &mut Session) -> bool {
        match gesture {
            Gesture::Tap { position, .. } if self.rect.contains(*position) => {
                if !self.range_bar().contains(*position) {
                    session.set_time(self.frame_at(session, position.x));
                }
                true
            }
            Gesture::DragBegin { point, .. } if self.rect.contains(point.position) => {
                let drag = self.grab(session, point.position);
                if drag == Drag::Scrub {
                    session.playing = false;
                    self.apply_drag(drag, session, point.position.x);
                }
                self.drag = Some(drag);
                true
            }
            Gesture::Drag { point, .. } => match self.drag {
                Some(drag) => {
                    self.apply_drag(drag, session, point.position.x);
                    true
                }
                None => false,
            },
            Gesture::DragEnd { point, .. } => match self.drag.take() {
                Some(drag) => {
                    self.apply_drag(drag, session, point.position.x);
                    true
                }
                None => false,
            },
            Gesture::Cancel => self.drag.take().is_some(),
            _ => false,
        }
    }

    /// Draws the ruler, lanes, range bar and playhead.
    pub fn draw(&self, session: &Session, list: &mut DrawList) {
        list.rect(self.rect, 0.0, theme::PANEL, theme::LINE, 0);
        let range = session.range;
        let (play_start, play_end) = session.play_range();
        let lanes_bottom = self.rect.max.y - RANGE_BAR;

        // Frames outside the playback range are shaded.
        let shade = Rgba::new(0.0, 0.0, 0.0, 0.25);
        let xs = self.x_at(session, play_start);
        let xe = self.x_at(session, play_end);
        if xs > self.rect.min.x {
            let r = Rect {
                min: self.rect.min,
                max: Vec2::new(xs, lanes_bottom),
            };
            list.rect(r, 0.0, shade, theme::NONE, 1);
        }
        if xe < self.rect.max.x {
            let r = Rect {
                min: Vec2::new(xe, self.rect.min.y),
                max: Vec2::new(self.rect.max.x, lanes_bottom),
            };
            list.rect(r, 0.0, shade, theme::NONE, 1);
        }

        // Ruler. While playing, the measured rate sits at the right end and
        // labels under it are left out.
        let readout = match (session.playing, self.measured_fps()) {
            (true, Some(fps)) => Some(format!("{fps:.1} / {:.0} fps", range.fps)),
            _ => None,
        };
        let readout_x =
            self.rect.max.x - 6.0 * readout.as_ref().map_or(0, |r| r.len()) as f32 - 6.0;
        let step = ruler_step(range.end - range.start, self.rect.width(), LABEL_SPACING);
        let mut frame = (range.start / step).ceil() * step;
        while frame <= range.end {
            let x = self.x_at(session, frame);
            let tick = [
                Vec2::new(x, self.rect.min.y),
                Vec2::new(x, self.rect.min.y + 6.0),
            ];
            list.polyline(&tick, 1.0, theme::LINE, 1);
            let label = format!("{frame}");
            if readout.is_none() || x + 6.0 * label.len() as f32 + 8.0 < readout_x {
                list.text(
                    Vec2::new(x + 2.0, self.rect.min.y + 6.0),
                    10.0,
                    theme::TEXT,
                    &label,
                    1,
                );
            }
            frame += step;
        }
        if let Some(readout) = readout {
            let at = Vec2::new(readout_x, self.rect.min.y + 6.0);
            list.text(at, 10.0, theme::ACTIVE, &readout, 3);
        }

        // Lanes.
        let mut y = self.rect.min.y + RULER;
        for lane in &self.lanes {
            if y + LANE > lanes_bottom {
                break;
            }
            match lane {
                Lane::Keys(keys) | Lane::AnimLayer { keys, .. } => {
                    let colour = if matches!(lane, Lane::Keys(_)) {
                        KEY
                    } else {
                        theme::TEXT
                    };
                    for key in keys {
                        let x = self.x_at(session, *key);
                        // A diamond, above the playhead: the key under
                        // the playhead is the one just set.
                        let mid = y + LANE * 0.5;
                        let reach = KEY_REACH.min(LANE * 0.5 - 1.0);
                        let diamond = [
                            Vec2::new(x, mid - reach),
                            Vec2::new(x + reach, mid),
                            Vec2::new(x, mid + reach),
                            Vec2::new(x - reach, mid),
                        ];
                        list.polygon(&diamond, colour, KEY_OUTLINE, 4);
                    }
                    if let Lane::AnimLayer { name, .. } = lane {
                        let at = Vec2::new(self.rect.min.x + 4.0, y);
                        list.text(at, 10.0, theme::TEXT, name, 2);
                    }
                }
                Lane::CacheStrip(states) => {
                    // One cell per frame, centred on the frame.
                    for (i, state) in states.iter().enumerate() {
                        let frame = range.start + i as f64;
                        let x0 = self.x_at(session, frame - 0.5).max(self.rect.min.x);
                        let x1 = self.x_at(session, frame + 0.5).min(self.rect.max.x);
                        if x1 <= x0 {
                            continue;
                        }
                        let cell = Rect::from_xywh(x0, y + 5.0, x1 - x0, LANE - 10.0);
                        list.rect(cell, 0.0, cache_colour(*state), theme::NONE, 2);
                    }
                }
                Lane::GraphEditor => {}
            }
            y += LANE;
        }

        // Range bar: the scene's range at the ends, the playback range
        // between its handles.
        let bar = self.range_bar();
        let track = Rect::from_xywh(bar.min.x, bar.min.y + 6.0, bar.width(), 4.0);
        list.rect(track, 2.0, theme::LINE, theme::NONE, 1);
        let inner = Rect {
            min: Vec2::new(xs, bar.min.y + 3.0),
            max: Vec2::new(xe.max(xs + 1.0), bar.max.y - 3.0),
        };
        let fill = Rgba::new(theme::TEXT.r, theme::TEXT.g, theme::TEXT.b, 0.22);
        list.rect(inner, 3.0, fill, theme::LINE, 2);
        for (x, active) in [
            (xs, self.drag == Some(Drag::RangeStart)),
            (xe, self.drag == Some(Drag::RangeEnd)),
        ] {
            let colour = if active { theme::ACTIVE } else { theme::TEXT };
            let grip = Rect::from_xywh(x - 2.0, bar.min.y + 1.0, 4.0, RANGE_BAR - 2.0);
            list.rect(grip, 1.0, colour, theme::NONE, 3);
        }
        let label_y = bar.min.y + 3.0;
        list.text(
            Vec2::new(bar.min.x + 3.0, label_y),
            9.0,
            theme::TEXT,
            &format!("{}", range.start),
            3,
        );
        let end_label = format!("{}", range.end);
        let end_x = bar.max.x - 6.0 * end_label.len() as f32 - 3.0;
        list.text(Vec2::new(end_x, label_y), 9.0, theme::TEXT, &end_label, 3);
        if (play_start, play_end) != (range.start, range.end) {
            let text = format!("{play_start} - {play_end}");
            let mid = (xs + xe) * 0.5 - 3.0 * text.len() as f32;
            list.text(Vec2::new(mid, label_y), 9.0, theme::TEXT, &text, 3);
        }

        // Playhead.
        let x = self.x_at(session, session.time());
        let head = [Vec2::new(x, self.rect.min.y), Vec2::new(x, lanes_bottom)];
        list.polyline(&head, 2.0, theme::ACTIVE, 3);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ovrig_input::StrokePoint;
    use ovrig_types::{Modifiers, PointerDevice, TimeRange};

    fn point_at(x: f32, y: f32) -> StrokePoint {
        StrokePoint {
            position: Vec2::new(x, y),
            pressure: 1.0,
            tilt: Vec2::default(),
            contact_size: 0.0,
            time: 0.0,
        }
    }

    fn point(x: f32) -> StrokePoint {
        point_at(x, 610.0)
    }

    fn drag(timeline: &mut Timeline, session: &mut Session, y: f32, from: f32, to: f32) {
        let device = PointerDevice::Pen;
        assert!(timeline.handle(
            &Gesture::DragBegin {
                device,
                point: point_at(from, y),
                modifiers: Modifiers::default(),
                buttons: Default::default(),
            },
            session
        ));
        let moved = Gesture::Drag {
            device,
            point: point_at(to, y),
        };
        assert!(timeline.handle(&moved, session));
        let end = Gesture::DragEnd {
            device,
            point: point_at(to, y),
        };
        assert!(timeline.handle(&end, session));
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
    fn the_range_bar_moves_and_slides_the_playback_range() {
        let mut session = Session::new(TimeRange {
            start: 1.0,
            end: 101.0,
            fps: 24.0,
        });
        let mut timeline = Timeline::new(Rect::from_xywh(0.0, 600.0, 1000.0, 80.0));
        let bar = timeline.range_bar().min.y + 4.0;
        // Pull the start handle to frame 21 and the end handle to 61.
        let x = |timeline: &Timeline, session: &Session, frame: f64| timeline.x_at(session, frame);
        let (first, last) = (x(&timeline, &session, 1.0), x(&timeline, &session, 101.0));
        // The axis is inset, so the end frames are whole on the pane.
        assert_eq!((first, last), (EDGE, 1000.0 - EDGE));
        let to = x(&timeline, &session, 21.0);
        drag(&mut timeline, &mut session, bar, first + 1.0, to);
        let to = x(&timeline, &session, 61.0);
        drag(&mut timeline, &mut session, bar, last - 1.0, to);
        assert_eq!(session.play_range(), (21.0, 61.0));
        // Grab the middle and slide by 10 frames.
        let (from, to) = (x(&timeline, &session, 41.0), x(&timeline, &session, 51.0));
        drag(&mut timeline, &mut session, bar, from, to);
        assert_eq!(session.play_range(), (31.0, 71.0));
        // Sliding stops at the scene's end without shrinking.
        drag(&mut timeline, &mut session, bar, to, 1000.0);
        assert_eq!(session.play_range(), (61.0, 101.0));
        // The range bar never scrubs.
        assert_eq!(session.time(), 1.0);
    }

    #[test]
    fn playback_speed_is_measured_while_playing() {
        let mut session = Session::new(TimeRange::default());
        let mut timeline = Timeline::new(Rect::from_xywh(0.0, 600.0, 1000.0, 80.0));
        session.toggle_play();
        for i in 0..20 {
            let now = i as f64 / 30.0;
            session.advance(if i == 0 { 0.0 } else { 1.0 / 30.0 });
            timeline.observe(now, &session);
        }
        let fps = timeline.measured_fps().unwrap();
        assert!((fps - 24.0).abs() < 3.0, "{fps}");
        session.toggle_play();
        timeline.observe(1.0, &session);
        assert_eq!(timeline.measured_fps(), None);
    }

    #[test]
    fn ruler_labels_keep_their_spacing() {
        assert_eq!(ruler_step(100.0, 1000.0, 44.0), 5.0);
        assert_eq!(ruler_step(1000.0, 1000.0, 44.0), 50.0);
        assert_eq!(ruler_step(10.0, 1000.0, 44.0), 1.0);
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
        // Three keys, each a diamond wider than the playhead and above it.
        let playhead = list.prims.iter().find(|p| p.stroke == theme::ACTIVE);
        let keys: Vec<_> = list.prims.iter().filter(|p| p.fill == KEY).collect();
        assert_eq!(keys.len(), 3);
        for key in &keys {
            assert!(key.bounds[2] > 2.0 * playhead.unwrap().radius_or_width);
            assert!(key.layer > playhead.unwrap().layer);
            assert!(
                key.bounds[0] >= timeline.rect.min.x
                    && key.bounds[0] + key.bounds[2] <= timeline.rect.max.x
            );
        }
        assert!(list
            .prims
            .iter()
            .any(|p| p.fill == cache_colour(FrameState::Cached)));
    }
}
