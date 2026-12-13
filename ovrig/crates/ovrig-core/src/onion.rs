//! Onion skin and motion trails: what to show, and the poses at other
//! frames both are drawn from. Display only; none of it is authored.

use ovrig_types::{PosePacket, Rgba};
use std::collections::HashMap;
use std::rc::Rc;

/// The most ghosts on one side of the current frame.
pub const MAX_GHOSTS: u32 = 10;
/// The widest spacing of ghosts, in frames.
pub const MAX_STEP: u32 = 10;
/// The least a motion trail fades to at its ends.
pub const TRAIL_FLOOR: f32 = 0.45;
/// The most frames a motion trail samples.
pub const MAX_TRAIL_SAMPLES: usize = 96;
/// ... while something is being dragged.
pub const MAX_TRAIL_SAMPLES_DRAGGING: usize = 24;

/// Onion skin and motion trail settings.
#[derive(Clone, Debug, PartialEq)]
pub struct OnionSkin {
    /// Whether ghosts are drawn.
    pub enabled: bool,
    /// Ghosts before the current frame.
    pub frames_before: u32,
    /// Ghosts after it.
    pub frames_after: u32,
    /// Frames between ghosts.
    pub frame_step: u32,
    /// The nearest ghost's opacity; farther ones fade from it.
    pub opacity: f32,
    /// The colour of the ghosts before.
    pub before_color: [f32; 3],
    /// The colour of the ghosts after.
    pub after_color: [f32; 3],
    /// No ghosts while playback runs.
    pub hide_during_playback: bool,
    /// Whether the selected controls' motion trails are drawn. Trails do
    /// not need `enabled`.
    pub trails: bool,
    /// Trails span the playback range and not just the ghosts' frames.
    pub trails_whole_timeline: bool,
}

impl Default for OnionSkin {
    fn default() -> OnionSkin {
        OnionSkin {
            enabled: false,
            frames_before: 2,
            frames_after: 2,
            frame_step: 1,
            opacity: 0.35,
            before_color: [0.95, 0.35, 0.25],
            after_color: [0.25, 0.6, 0.95],
            hide_during_playback: false,
            trails: false,
            trails_whole_timeline: false,
        }
    }
}

impl OnionSkin {
    /// Whether ghosts are drawn now.
    pub fn shown(&self, playing: bool) -> bool {
        self.enabled
            && !(playing && self.hide_during_playback)
            && (self.frames_before > 0 || self.frames_after > 0)
    }

    /// The ghosts' frames relative to the current one: those before,
    /// nearest first, then those after, nearest first.
    pub fn offsets(&self) -> Vec<i32> {
        let step = self.frame_step.max(1) as i32;
        let before = (1..=self.frames_before as i32).map(|i| -step * i);
        let after = (1..=self.frames_after as i32).map(|i| step * i);
        before.chain(after).collect()
    }

    /// The colour and opacity of the ghost at `offset`: its side's colour,
    /// fading with distance down to the last ghost.
    pub fn tint(&self, offset: i32) -> Rgba {
        let (color, count) = if offset < 0 {
            (self.before_color, self.frames_before)
        } else {
            (self.after_color, self.frames_after)
        };
        let step = self.frame_step.max(1) as i32;
        let nth = (offset.abs() / step).max(1) as f32;
        let fade = 1.0 - (nth - 1.0) / count.max(1) as f32;
        Rgba {
            r: color[0],
            g: color[1],
            b: color[2],
            a: (self.opacity * fade).clamp(0.0, 1.0),
        }
    }

    /// How strongly a trail is drawn `offset` frames from the current one:
    /// full at it, fading evenly to [`TRAIL_FLOOR`] at the last ghost's
    /// frame and staying there beyond it, so the whole arc reads as
    /// usdview's trails do.
    pub fn trail_fade(&self, offset: f64) -> f32 {
        let count = if offset < 0.0 {
            self.frames_before
        } else {
            self.frames_after
        };
        let reach = (count.max(1) * self.frame_step.max(1)) as f64;
        let d = (offset.abs() / reach).min(1.0) as f32;
        1.0 + (TRAIL_FLOOR - 1.0) * d
    }

    /// The first and last frame a trail covers at `now`.
    pub fn trail_range(&self, now: f64, play: (f64, f64)) -> (f64, f64) {
        if self.trails_whole_timeline {
            return (play.0.round(), play.1.round());
        }
        let step = self.frame_step.max(1) as f64;
        (
            now.round() - self.frames_before as f64 * step,
            now.round() + self.frames_after as f64 * step,
        )
    }

    /// The frames a trail samples: every frame of its range, or, past
    /// `most`, the current frame, the ghosts' frames, the ends and the
    /// keys, with the rest spread evenly between them.
    pub fn trail_frames(&self, now: f64, play: (f64, f64), keys: &[f64], most: usize) -> Vec<f64> {
        let (first, last) = self.trail_range(now, play);
        if last < first {
            return Vec::new();
        }
        let (first, last) = (first as i64, last as i64);
        let all = (last - first + 1) as usize;
        if all <= most.max(2) {
            return (first..=last).map(|f| f as f64).collect();
        }
        let now = now.round() as i64;
        let mut kept: Vec<i64> = vec![first, last, now];
        kept.extend(self.offsets().iter().map(|o| now + *o as i64));
        kept.extend(keys.iter().map(|k| k.round() as i64));
        kept.retain(|f| (first..=last).contains(f));
        kept.sort_unstable();
        kept.dedup();
        let spare = most.saturating_sub(kept.len());
        if spare > 0 {
            let stride = (all as f64 / spare as f64).max(1.0);
            let mut at = first as f64 + stride * 0.5;
            while at < last as f64 {
                kept.push(at.round() as i64);
                at += stride;
            }
            kept.sort_unstable();
            kept.dedup();
        }
        kept.into_iter().map(|f| f as f64).collect()
    }
}

fn key(time: f64) -> i64 {
    (time * 1000.0).round() as i64
}

/// Poses at frames other than the current one, kept while nothing they
/// depend on changes. The viewport fills it, a few evaluations a frame; a
/// tool asks for the frames it wants and draws from what has arrived.
#[derive(Debug, Default)]
pub struct PoseCache {
    poses: HashMap<i64, (Rc<PosePacket>, bool)>,
    /// Poses that preview an edit not yet landed, each with the count of
    /// previews it was made at. They stand in front of the kept ones while
    /// the edit is dragged.
    previews: HashMap<i64, (Rc<PosePacket>, bool, u64)>,
    stamp: u64,
    wanted: Vec<f64>,
    /// How many ghosts are asked for and how many are drawn, for a tool to
    /// report.
    pub ghosts: (u32, u32),
}

impl PoseCache {
    /// The most poses kept.
    pub const CAPACITY: usize = 512;

    /// Drops every pose when `stamp` is not the one they were made under.
    pub fn validate(&mut self, stamp: u64) {
        if stamp != self.stamp {
            self.stamp = stamp;
            self.poses.clear();
            self.previews.clear();
        }
    }

    /// The pose at `time`, if it has arrived. Its points may have been left
    /// out; [`PoseCache::full`] is the one with them.
    pub fn get(&self, time: f64) -> Option<&Rc<PosePacket>> {
        let previewed = self.previews.get(&key(time)).map(|(pose, _, _)| pose);
        previewed.or_else(|| self.poses.get(&key(time)).map(|(pose, _)| pose))
    }

    /// The pose at `time` with its points.
    pub fn full(&self, time: f64) -> Option<&Rc<PosePacket>> {
        let previewed = self
            .previews
            .get(&key(time))
            .filter(|(_, full, _)| *full)
            .map(|(pose, _, _)| pose);
        previewed.or_else(|| {
            self.poses
                .get(&key(time))
                .filter(|(_, full)| *full)
                .map(|(pose, _)| pose)
        })
    }

    /// Keeps `pose` as the preview at `time`, made at preview `count`.
    pub fn insert_preview(&mut self, time: f64, pose: PosePacket, full: bool, count: u64) {
        self.previews
            .insert(key(time), (Rc::new(pose), full, count));
    }

    /// The preview count the preview at `time` was made at; with `full`,
    /// only if its points are in it.
    pub fn previewed(&self, time: f64, full: bool) -> Option<u64> {
        self.previews
            .get(&key(time))
            .filter(|(_, has, _)| *has || !full)
            .map(|(_, _, count)| *count)
    }

    /// How many frames hold a preview.
    pub fn previews(&self) -> usize {
        self.previews.len()
    }

    /// Drops the previews: the edit landed or was let go.
    pub fn end_preview(&mut self) {
        self.previews.clear();
    }

    /// Keeps `pose` for `time`; `full` says its points are in it.
    pub fn insert(&mut self, time: f64, pose: PosePacket, full: bool) {
        if self.poses.len() >= Self::CAPACITY {
            self.poses.clear();
        }
        self.poses.insert(key(time), (Rc::new(pose), full));
    }

    /// Asks for the poses at `times`, transforms only, by the next frames.
    pub fn want(&mut self, times: impl IntoIterator<Item = f64>) {
        self.wanted.extend(times);
    }

    /// What was asked for since the last call.
    pub fn take_wanted(&mut self) -> Vec<f64> {
        std::mem::take(&mut self.wanted)
    }

    /// How many poses are kept.
    pub fn len(&self) -> usize {
        self.poses.len()
    }

    /// Whether no pose is kept.
    pub fn is_empty(&self) -> bool {
        self.poses.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ghosts_sit_a_step_apart_and_fade_with_distance() {
        let onion = OnionSkin {
            enabled: true,
            frames_before: 2,
            frames_after: 3,
            frame_step: 4,
            ..OnionSkin::default()
        };
        assert_eq!(onion.offsets(), vec![-4, -8, 4, 8, 12]);
        assert!((onion.tint(-4).a - 0.35).abs() < 1e-6);
        assert!((onion.tint(-8).a - 0.175).abs() < 1e-6);
        assert!((onion.tint(12).a - 0.35 / 3.0).abs() < 1e-6);
        assert_eq!(onion.tint(-4).r, 0.95);
        assert_eq!(onion.tint(4).b, 0.95);
    }

    #[test]
    fn ghosts_show_when_enabled_and_not_hidden_by_playback() {
        let mut onion = OnionSkin::default();
        assert!(!onion.shown(false));
        onion.enabled = true;
        assert!(onion.shown(false) && onion.shown(true));
        onion.hide_during_playback = true;
        assert!(onion.shown(false) && !onion.shown(true));
        onion.frames_before = 0;
        onion.frames_after = 0;
        assert!(!onion.shown(false));
    }

    #[test]
    fn a_trail_fades_from_the_current_frame_to_the_last_ghost() {
        let onion = OnionSkin::default();
        assert_eq!(onion.trail_fade(0.0), 1.0);
        assert!((onion.trail_fade(1.0) - 0.725).abs() < 1e-6);
        assert!((onion.trail_fade(-2.0) - TRAIL_FLOOR).abs() < 1e-6);
        assert!((onion.trail_fade(30.0) - TRAIL_FLOOR).abs() < 1e-6);
    }

    #[test]
    fn a_long_trail_keeps_the_frames_that_matter() {
        let onion = OnionSkin {
            trails: true,
            trails_whole_timeline: true,
            ..OnionSkin::default()
        };
        let frames = onion.trail_frames(500.0, (1.0, 1000.0), &[250.0, 777.0], 96);
        assert!(frames.len() <= 96 + 8, "{}", frames.len());
        for must in [1.0, 1000.0, 500.0, 498.0, 499.0, 501.0, 502.0, 250.0, 777.0] {
            assert!(frames.contains(&must), "{must} is kept");
        }
        assert!(frames.windows(2).all(|w| w[0] < w[1]));
        // A short one is every frame.
        let near = OnionSkin::default().trail_frames(10.0, (1.0, 1000.0), &[], 96);
        assert_eq!(near, vec![8.0, 9.0, 10.0, 11.0, 12.0]);
    }

    #[test]
    fn poses_last_until_the_stamp_changes() {
        let mut cache = PoseCache::default();
        cache.validate(1);
        cache.insert(4.0, PosePacket::default(), false);
        cache.validate(1);
        assert!(cache.get(4.0).is_some() && cache.full(4.0).is_none());
        cache.insert(4.0, PosePacket::default(), true);
        assert!(cache.full(4.0).is_some());
        cache.validate(2);
        assert!(cache.is_empty());
    }

    #[test]
    fn a_preview_stands_in_front_of_the_kept_pose_until_it_ends() {
        let at = |generation| PosePacket {
            generation,
            ..PosePacket::default()
        };
        let mut cache = PoseCache::default();
        cache.validate(1);
        cache.insert(4.0, at(1), true);
        assert_eq!(cache.previewed(4.0, false), None);
        cache.insert_preview(4.0, at(2), false, 7);
        assert_eq!(cache.get(4.0).unwrap().generation, 2);
        // Without its points the preview is no ghost's pose.
        assert_eq!(cache.full(4.0).unwrap().generation, 1);
        assert_eq!(cache.previewed(4.0, false), Some(7));
        assert_eq!(cache.previewed(4.0, true), None);
        cache.insert_preview(4.0, at(3), true, 8);
        assert_eq!(cache.full(4.0).unwrap().generation, 3);
        assert_eq!(cache.previewed(4.0, true), Some(8));
        cache.end_preview();
        assert_eq!(cache.get(4.0).unwrap().generation, 1);
        assert_eq!(cache.previewed(4.0, false), None);
    }
}
