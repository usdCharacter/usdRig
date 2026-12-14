//! Curves of held keys, as the demo scene keeps and evaluates them: the
//! graph editor's edits on plain (time, value) pairs, with the engine's
//! rules for moves.
//! Tangents and extrapolation are spline edits, which the demo has none of.

use ovrig_types::{CurveEdit, Error, Result, Status};

/// The least room a moved key keeps from a key that stays, unsnapped.
const MIN_GAP: f64 = 1e-6;

/// A whole frame, halves away from zero.
fn snap_time(time: f64) -> f64 {
    time.signum() * (time.abs() + 0.5).floor()
}

/// The value at `time`: the last key at or before it, the first key before
/// them all; `None` with no keys.
pub fn value_at(keys: &[(f64, f64)], time: f64) -> Option<f64> {
    let first = keys.first()?;
    Some(
        keys.iter()
            .take_while(|k| k.0 <= time)
            .last()
            .map_or(first.1, |k| k.1),
    )
}

/// The keys of `keys` at `times`, by index, ascending.
fn named(keys: &[(f64, f64)], times: &[f64]) -> Vec<usize> {
    let mut out: Vec<usize> = (0..keys.len())
        .filter(|&i| times.contains(&keys[i].0))
        .collect();
    out.dedup();
    out
}

/// Moves the keys at `moving` (indices, ascending) by `dt` and `dv`. Keys
/// are placed in the direction of travel, each bounded by the key placed
/// before it and by the keys that stay; one with no room keeps its time.
fn move_keys(keys: &mut [(f64, f64)], moving: &[usize], dt: f64, dv: f64, snap: bool) {
    let gap = if snap { 1.0 } else { MIN_GAP };
    let fixed: Vec<f64> = (0..keys.len())
        .filter(|i| !moving.contains(i))
        .map(|i| keys[i].0)
        .collect();
    let forward = dt >= 0.0;
    let order: Vec<usize> = if forward {
        moving.iter().rev().copied().collect()
    } else {
        moving.to_vec()
    };
    let mut placed: Vec<(usize, f64)> = Vec::new();
    let mut limit: Option<f64> = None;
    for index in order {
        let time = keys[index].0;
        let mut low = fixed
            .iter()
            .copied()
            .filter(|t| *t < time)
            .fold(None, |a: Option<f64>, t| Some(a.map_or(t, |a| a.max(t))));
        let mut high = fixed
            .iter()
            .copied()
            .filter(|t| *t > time)
            .fold(None, |a: Option<f64>, t| Some(a.map_or(t, |a| a.min(t))));
        if let Some(limit) = limit {
            if forward {
                high = Some(high.map_or(limit, |h| h.min(limit)));
            } else {
                low = Some(low.map_or(limit, |l| l.max(limit)));
            }
        }
        let target = if snap {
            snap_time(time + dt)
        } else {
            time + dt
        };
        let target = match (low, high) {
            (Some(l), Some(h)) if l + gap > h - gap => time,
            _ => {
                let t = low.map_or(target, |l| target.max(l + gap));
                high.map_or(t, |h| t.min(h - gap))
            }
        };
        placed.push((index, target));
        limit = Some(target);
    }
    // A key that kept its time can sit on another's landing: move no time
    // rather than lose a key.
    let mut targets: Vec<f64> = placed.iter().map(|p| p.1).collect();
    targets.sort_by(f64::total_cmp);
    let clash =
        targets.windows(2).any(|w| w[0] == w[1]) || targets.iter().any(|t| fixed.contains(t));
    for (index, target) in placed {
        if !clash {
            keys[index].0 = target;
        }
        keys[index].1 += dv;
    }
    keys.sort_by(|a, b| a.0.total_cmp(&b.0));
}

/// Applies a graph editor edit to held keys. `fallback` is the value an
/// insert keys an empty curve at.
pub fn apply(keys: &mut Vec<(f64, f64)>, edit: &CurveEdit, fallback: f64) -> Result<()> {
    let times = match edit {
        CurveEdit::InsertKey { time } => {
            if !time.is_finite() {
                return Err(Error::new(
                    Status::InvalidArgument,
                    "needs a finite time to key",
                ));
            }
            if !keys.iter().any(|k| k.0 == *time) {
                let value = value_at(keys, *time).unwrap_or(fallback);
                keys.push((*time, value));
                keys.sort_by(|a, b| a.0.total_cmp(&b.0));
            }
            return Ok(());
        }
        CurveEdit::Tangents { .. }
        | CurveEdit::Break { .. }
        | CurveEdit::Unify { .. }
        | CurveEdit::SetTangent { .. }
        | CurveEdit::CurveType { .. }
        | CurveEdit::Extrapolate { .. } => {
            return Err(Error::new(
                Status::InvalidArgument,
                "is animated by time samples, which have no tangents or extrapolation",
            ))
        }
        CurveEdit::SetPreValue { .. } | CurveEdit::Single { .. } => {
            return Err(Error::new(
                Status::InvalidArgument,
                "is animated by time samples, which arrive and leave at one value",
            ))
        }
        CurveEdit::Replace { keys: new, .. } => {
            let ordered = new.windows(2).all(|pair| pair[0].time < pair[1].time);
            if !ordered
                || new
                    .iter()
                    .any(|k| !(k.time.is_finite() && k.value.is_finite()))
            {
                return Err(Error::new(
                    Status::InvalidArgument,
                    "needs finite keys in order, each at its own time",
                ));
            }
            *keys = new.iter().map(|k| (k.time, k.value)).collect();
            return Ok(());
        }
        CurveEdit::MoveKeys { times, .. }
        | CurveEdit::MovePre { times, .. }
        | CurveEdit::SetValue { times, .. }
        | CurveEdit::DeleteKeys { times } => times,
    };
    let indices = named(keys, times);
    if indices.is_empty() {
        return Err(Error::new(
            Status::InvalidArgument,
            "has no key at those times",
        ));
    }
    match edit {
        CurveEdit::MoveKeys { dt, dv, snap, .. } => {
            if !dt.is_finite() || !dv.is_finite() {
                return Err(Error::new(Status::InvalidArgument, "needs a finite move"));
            }
            move_keys(keys, &indices, *dt, *dv, *snap);
        }
        // Samples have no arriving value of their own to move.
        CurveEdit::MovePre { dt, dv, snap, .. } => {
            if !dt.is_finite() || !dv.is_finite() {
                return Err(Error::new(Status::InvalidArgument, "needs a finite move"));
            }
            move_keys(keys, &indices, *dt, 0.0, *snap);
        }
        CurveEdit::SetValue { value, .. } => {
            for i in indices {
                keys[i].1 = *value;
            }
        }
        CurveEdit::DeleteKeys { .. } => {
            let mut i = 0;
            keys.retain(|_| {
                let keep = !indices.contains(&i);
                i += 1;
                keep
            });
        }
        _ => {}
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_move_stops_short_of_a_key_that_stays() {
        let mut keys = vec![(1.0, 0.0), (10.0, 20.0)];
        let edit = CurveEdit::MoveKeys {
            times: vec![10.0],
            dt: -12.0,
            dv: 1.0,
            snap: true,
        };
        apply(&mut keys, &edit, 0.0).unwrap();
        assert_eq!(keys, vec![(1.0, 0.0), (2.0, 21.0)]);
    }

    #[test]
    fn moved_keys_keep_their_order() {
        let mut keys = vec![(1.0, 0.0), (2.0, 1.0), (3.0, 2.0), (8.0, 0.0)];
        let edit = CurveEdit::MoveKeys {
            times: vec![1.0, 2.0],
            dt: 10.0,
            dv: 0.0,
            snap: true,
        };
        apply(&mut keys, &edit, 0.0).unwrap();
        let times: Vec<f64> = keys.iter().map(|k| k.0).collect();
        assert_eq!(times, vec![1.0, 2.0, 3.0, 8.0]);
    }

    #[test]
    fn an_insert_keys_the_curve_where_it_is() {
        let mut keys = vec![(0.0, 0.0), (10.0, 10.0)];
        apply(&mut keys, &CurveEdit::InsertKey { time: 4.0 }, 99.0).unwrap();
        assert_eq!(keys[1], (4.0, 0.0));
        let mut empty = Vec::new();
        apply(&mut empty, &CurveEdit::InsertKey { time: 4.0 }, 7.0).unwrap();
        assert_eq!(empty, vec![(4.0, 7.0)]);
    }

    #[test]
    fn samples_take_no_tangents() {
        let mut keys = vec![(0.0, 0.0)];
        let edit = CurveEdit::Break { times: vec![0.0] };
        assert!(apply(&mut keys, &edit, 0.0).is_err());
        let delete = CurveEdit::DeleteKeys { times: vec![5.0] };
        assert!(apply(&mut keys, &delete, 0.0).is_err());
    }
}
