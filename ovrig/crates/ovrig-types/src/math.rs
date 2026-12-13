//! Matrix and rotation helpers in USD's convention: row vectors, so a point
//! transforms as `p * M`, matrices compose left to right (`local * parent`)
//! and the translation sits in elements 12, 13 and 14.
//!
//! The avar helpers mirror RigExec's control composition,
//! `S * R(order) * Rspin * T`, so the gizmo writes the values the evaluator
//! reads back.

use crate::{Matrix4, IDENTITY};

/// A 3-vector.
pub type Vec3 = [f64; 3];

/// `a * b`.
pub fn mul(a: &Matrix4, b: &Matrix4) -> Matrix4 {
    let mut out = [0.0; 16];
    for r in 0..4 {
        for c in 0..4 {
            out[r * 4 + c] = (0..4).map(|k| a[r * 4 + k] * b[k * 4 + c]).sum();
        }
    }
    out
}

/// The inverse, or `None` for a singular matrix.
pub fn inverse(m: &Matrix4) -> Option<Matrix4> {
    // Gauss-Jordan with partial pivoting.
    let mut a = *m;
    let mut inv = IDENTITY;
    for col in 0..4 {
        let pivot =
            (col..4).max_by(|&x, &y| a[x * 4 + col].abs().total_cmp(&a[y * 4 + col].abs()))?;
        if a[pivot * 4 + col].abs() < 1e-14 {
            return None;
        }
        for k in 0..4 {
            a.swap(col * 4 + k, pivot * 4 + k);
            inv.swap(col * 4 + k, pivot * 4 + k);
        }
        let p = a[col * 4 + col];
        for k in 0..4 {
            a[col * 4 + k] /= p;
            inv[col * 4 + k] /= p;
        }
        for row in 0..4 {
            if row != col {
                let f = a[row * 4 + col];
                if f != 0.0 {
                    for k in 0..4 {
                        a[row * 4 + k] -= f * a[col * 4 + k];
                        inv[row * 4 + k] -= f * inv[col * 4 + k];
                    }
                }
            }
        }
    }
    Some(inv)
}

/// A point through `m`.
pub fn transform_point(m: &Matrix4, p: Vec3) -> Vec3 {
    let mut out = [0.0; 3];
    for (c, o) in out.iter_mut().enumerate() {
        *o = p[0] * m[c] + p[1] * m[4 + c] + p[2] * m[8 + c] + m[12 + c];
    }
    out
}

/// A direction through `m` (no translation).
pub fn transform_vector(m: &Matrix4, v: Vec3) -> Vec3 {
    let mut out = [0.0; 3];
    for (c, o) in out.iter_mut().enumerate() {
        *o = v[0] * m[c] + v[1] * m[4 + c] + v[2] * m[8 + c];
    }
    out
}

/// The translation.
pub fn translation(m: &Matrix4) -> Vec3 {
    [m[12], m[13], m[14]]
}

/// A pure translation.
pub fn translate(t: Vec3) -> Matrix4 {
    let mut m = IDENTITY;
    m[12] = t[0];
    m[13] = t[1];
    m[14] = t[2];
    m
}

/// A pure scale.
pub fn scale(s: Vec3) -> Matrix4 {
    let mut m = IDENTITY;
    m[0] = s[0];
    m[5] = s[1];
    m[10] = s[2];
    m
}

/// Row `i` of the linear part: where local axis `i` points.
pub fn axis(m: &Matrix4, i: usize) -> Vec3 {
    [m[i * 4], m[i * 4 + 1], m[i * 4 + 2]]
}

/// `a + b`.
pub fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

/// `a - b`.
pub fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// `a * s`.
pub fn scaled(a: Vec3, s: f64) -> Vec3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

/// Dot product.
pub fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Cross product.
pub fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Length.
pub fn length(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}

/// `a` scaled to unit length; zero stays zero.
pub fn normalize(a: Vec3) -> Vec3 {
    let l = length(a);
    if l > 0.0 {
        scaled(a, 1.0 / l)
    } else {
        a
    }
}

/// The rotation part with scale and translation removed: unit rows,
/// re-orthogonalised, right-handed.
pub fn rotation_only(m: &Matrix4) -> Matrix4 {
    let x = normalize(axis(m, 0));
    let mut y = axis(m, 1);
    y = normalize(sub(y, scaled(x, dot(x, y))));
    // Always right-handed: a reflection stays in the scale, not the rotation.
    let z = normalize(cross(x, y));
    let mut out = IDENTITY;
    for (i, row) in [x, y, z].iter().enumerate() {
        out[i * 4..i * 4 + 3].copy_from_slice(row);
    }
    out
}

/// A rotation of `degrees` about the unit `axis`, right-handed.
pub fn axis_rotation(axis: Vec3, degrees: f64) -> Matrix4 {
    let a = normalize(axis);
    let (s, c) = degrees.to_radians().sin_cos();
    let t = 1.0 - c;
    let (x, y, z) = (a[0], a[1], a[2]);
    // Column-vector Rodrigues matrix, transposed for row vectors.
    let col = [
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ];
    let mut m = IDENTITY;
    for r in 0..3 {
        for k in 0..3 {
            m[r * 4 + k] = col[k][r];
        }
    }
    m
}

const AXES: [Vec3; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

/// RigExec's rotation orders (`avars:rotationOrder`), first-applied axis
/// first.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum RotationOrder {
    /// X, then Y, then Z.
    #[default]
    Xyz,
    /// X, Z, Y.
    Xzy,
    /// Y, X, Z.
    Yxz,
    /// Y, Z, X.
    Yzx,
    /// Z, X, Y.
    Zxy,
    /// Z, Y, X.
    Zyx,
}

impl RotationOrder {
    /// Every order.
    pub const ALL: [RotationOrder; 6] = [
        RotationOrder::Xyz,
        RotationOrder::Xzy,
        RotationOrder::Yxz,
        RotationOrder::Yzx,
        RotationOrder::Zxy,
        RotationOrder::Zyx,
    ];

    /// Axis indices in application order.
    pub fn axes(self) -> [usize; 3] {
        match self {
            RotationOrder::Xyz => [0, 1, 2],
            RotationOrder::Xzy => [0, 2, 1],
            RotationOrder::Yxz => [1, 0, 2],
            RotationOrder::Yzx => [1, 2, 0],
            RotationOrder::Zxy => [2, 0, 1],
            RotationOrder::Zyx => [2, 1, 0],
        }
    }

    /// Parses `"XYZ"` and the like, case-insensitively.
    pub fn parse(text: &str) -> Option<RotationOrder> {
        RotationOrder::ALL
            .into_iter()
            .find(|o| format!("{o:?}").eq_ignore_ascii_case(text))
    }
}

/// Rx, Ry and Rz in degrees applied in `order`.
pub fn euler_rotation(order: RotationOrder, degrees: Vec3) -> Matrix4 {
    let mut m = IDENTITY;
    for i in order.axes() {
        if degrees[i] != 0.0 {
            m = mul(&m, &axis_rotation(AXES[i], degrees[i]));
        }
    }
    m
}

fn unwrap(angle: f64, hint: f64) -> f64 {
    angle + 360.0 * ((hint - angle) / 360.0).round()
}

/// Euler angles in degrees for a pure rotation, each landing nearest its
/// `hint` (the previous values) so a drag past 180 degrees keeps going.
pub fn decompose_euler(rotation: &Matrix4, order: RotationOrder, hint: Vec3) -> Vec3 {
    let [i, j, k] = order.axes();
    // Column-vector R = Rk * Rj * Ri is the transpose of the row-vector M.
    let r = |row: usize, col: usize| rotation[col * 4 + row];
    let cyclic = matches!((i, j, k), (0, 1, 2) | (1, 2, 0) | (2, 0, 1));
    let s = if cyclic { 1.0 } else { -1.0 };
    let sin_b = (-s * r(k, i)).clamp(-1.0, 1.0);
    let b = sin_b.asin();
    let (a, c) = if b.cos() > 1e-9 {
        ((s * r(k, j)).atan2(r(k, k)), (s * r(j, i)).atan2(r(i, i)))
    } else {
        ((-s * r(j, k)).atan2(r(j, j)), 0.0)
    };
    let mut out = [0.0; 3];
    out[i] = a.to_degrees();
    out[j] = b.to_degrees();
    out[k] = c.to_degrees();
    for axis in 0..3 {
        out[axis] = unwrap(out[axis], hint[axis]);
    }
    // The other solution of the same rotation, when it lands nearer the hint.
    let mut alt = [0.0; 3];
    alt[i] = unwrap(out[i] + 180.0, hint[i]);
    alt[j] = unwrap(180.0 - out[j], hint[j]);
    alt[k] = unwrap(out[k] + 180.0, hint[k]);
    let distance = |v: &Vec3| (0..3).map(|a| (v[a] - hint[a]).abs()).sum::<f64>();
    if distance(&alt) + 1e-9 < distance(&out) {
        alt
    } else {
        out
    }
}

/// The evaluator's floor on scale avars: finite magnitudes below 1e-4 become
/// a signed 1e-4, anything not finite becomes 1.
pub fn normalize_avar_scale(value: f64) -> f64 {
    if !value.is_finite() {
        1.0
    } else if value.abs() < 1e-4 {
        1e-4f64.copysign(value)
    } else {
        value
    }
}

/// A control's channel values.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Avars {
    /// `avars:tx`, `ty`, `tz`.
    pub translate: Vec3,
    /// `avars:rx`, `ry`, `rz`, degrees, as authored (before the sign).
    pub rotate: Vec3,
    /// `avars:sx`, `sy`, `sz`.
    pub scale: Vec3,
    /// `avars:rspin`, degrees about +X after the Euler rotation.
    pub rspin: f64,
    /// `avars:rotationOrder`.
    pub order: RotationOrder,
    /// `avars:rotationSign`: -1 on a mirrored axis.
    pub sign: Vec3,
}

impl Default for Avars {
    fn default() -> Avars {
        Avars {
            translate: [0.0; 3],
            rotate: [0.0; 3],
            scale: [1.0; 3],
            rspin: 0.0,
            order: RotationOrder::Xyz,
            sign: [1.0; 3],
        }
    }
}

impl Avars {
    /// The effective Euler angles (authored times sign).
    pub fn effective_rotate(&self) -> Vec3 {
        [
            self.rotate[0] * self.sign[0],
            self.rotate[1] * self.sign[1],
            self.rotate[2] * self.sign[2],
        ]
    }

    /// The rotation `R(order) * Rspin`.
    pub fn rotation(&self) -> Matrix4 {
        let mut m = euler_rotation(self.order, self.effective_rotate());
        if self.rspin != 0.0 {
            m = mul(&m, &axis_rotation(AXES[0], self.rspin * self.sign[0]));
        }
        m
    }

    /// `S * R(order) * Rspin * T`.
    pub fn matrix(&self) -> Matrix4 {
        let s = self.scale.map(normalize_avar_scale);
        let mut m = mul(&scale(s), &self.rotation());
        m[12] = self.translate[0];
        m[13] = self.translate[1];
        m[14] = self.translate[2];
        m
    }

    /// Sets the rotation avars from a pure rotation, keeping rspin, landing
    /// nearest the current values.
    pub fn set_rotation(&mut self, rotation: &Matrix4) {
        let mut euler = *rotation;
        if self.rspin != 0.0 {
            let spin = axis_rotation(AXES[0], -self.rspin * self.sign[0]);
            euler = mul(&euler, &spin);
        }
        let effective = decompose_euler(&euler, self.order, self.effective_rotate());
        for (a, angle) in effective.iter().enumerate() {
            self.rotate[a] = angle * self.sign[a];
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: &Matrix4, b: &Matrix4) -> bool {
        a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-9)
    }

    #[test]
    fn inverse_undoes_a_transform() {
        let m = mul(
            &mul(
                &scale([2.0, 3.0, 0.5]),
                &axis_rotation([1.0, 2.0, 3.0], 37.0),
            ),
            &translate([4.0, -5.0, 6.0]),
        );
        assert!(close(&mul(&m, &inverse(&m).unwrap()), &IDENTITY));
        assert!(inverse(&scale([1.0, 0.0, 1.0])).is_none());
    }

    #[test]
    fn rotation_about_z_turns_x_toward_y() {
        let m = axis_rotation([0.0, 0.0, 1.0], 90.0);
        let p = transform_point(&m, [1.0, 0.0, 0.0]);
        assert!((p[0]).abs() < 1e-12 && (p[1] - 1.0).abs() < 1e-12);
    }

    #[test]
    fn row_vector_order_applies_x_first() {
        // Rotating +Y by X then Z: X 90 takes it to +Z, Z leaves +Z alone.
        let m = euler_rotation(RotationOrder::Xyz, [90.0, 0.0, 90.0]);
        let p = transform_vector(&m, [0.0, 1.0, 0.0]);
        assert!((p[2] - 1.0).abs() < 1e-12, "{p:?}");
    }

    #[test]
    fn euler_round_trips_in_every_order() {
        let angles = [
            [10.0, 20.0, 30.0],
            [-170.0, 45.0, 95.0],
            [0.0, -60.0, 0.0],
            [33.0, 89.0, -12.0],
        ];
        for order in RotationOrder::ALL {
            for a in angles {
                let m = euler_rotation(order, a);
                let back = decompose_euler(&m, order, a);
                assert!(
                    close(&euler_rotation(order, back), &m),
                    "{order:?} {a:?} -> {back:?}"
                );
                for i in 0..3 {
                    assert!((back[i] - a[i]).abs() < 1e-6, "{order:?} {a:?} -> {back:?}");
                }
            }
        }
    }

    #[test]
    fn gimbal_lock_still_reproduces_the_rotation() {
        for order in RotationOrder::ALL {
            let mut a = [25.0, 25.0, 25.0];
            a[order.axes()[1]] = 90.0;
            let m = euler_rotation(order, a);
            let back = decompose_euler(&m, order, [0.0; 3]);
            assert!(close(&euler_rotation(order, back), &m), "{order:?}");
        }
    }

    #[test]
    fn hints_carry_angles_past_180() {
        let m = euler_rotation(RotationOrder::Xyz, [0.0, 0.0, 200.0]);
        let back = decompose_euler(&m, RotationOrder::Xyz, [0.0, 0.0, 190.0]);
        assert!((back[2] - 200.0).abs() < 1e-9, "{back:?}");
    }

    #[test]
    fn avars_compose_and_set_rotation_round_trips() {
        let mut avars = Avars {
            translate: [1.0, 2.0, 3.0],
            rotate: [10.0, -20.0, 30.0],
            scale: [2.0, 1.0, 1.0],
            rspin: 15.0,
            order: RotationOrder::Zxy,
            sign: [-1.0, 1.0, 1.0],
        };
        let rotation = avars.rotation();
        let m = avars.matrix();
        assert_eq!(translation(&m), [1.0, 2.0, 3.0]);
        let before = avars.rotate;
        avars.rotate = [0.0; 3];
        avars.set_rotation(&rotation);
        assert!(close(&avars.rotation(), &rotation));
        // The hint was zero, so the solution may differ, but not the result.
        let _ = before;
        assert_eq!(RotationOrder::parse("zxy"), Some(RotationOrder::Zxy));
        assert_eq!(normalize_avar_scale(0.0), 1e-4);
        assert_eq!(normalize_avar_scale(f64::NAN), 1.0);
    }
}
