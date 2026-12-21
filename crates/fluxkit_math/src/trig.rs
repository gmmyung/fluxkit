//! Trigonometric helpers isolated behind a small API.

use crate::angle::wrap;
use crate::scalar::sqrt;

/// Returns `sin(theta)`.
#[inline]
pub fn sin(theta: f32) -> f32 {
    sin_cos(theta).0
}

/// Returns `cos(theta)`.
#[inline]
pub fn cos(theta: f32) -> f32 {
    sin_cos(theta).1
}

#[cold]
#[inline(never)]
fn inv_sqrt_slow(norm2: f32) -> f32 {
    1.0 / sqrt(norm2)
}

/// Returns `(sin(theta), cos(theta))` for an angle already wrapped into `[-pi, pi)`.
#[inline]
pub fn sin_cos_wrapped(theta: f32) -> (f32, f32) {
    let (s, c) = micromath::F32Ext::sin_cos(theta);
    let norm2 = s * s + c * c;
    if !norm2.is_finite() || norm2 <= 0.0 {
        return (s, c);
    }

    // For `micromath::F32Ext::sin_cos` on `[-pi, pi)`, `norm2` lies tightly around 1.0
    // (~[0.996, 1.004]), so two division-free Newton-Raphson iterations starting from 1.0
    // converge to full `f32` precision (< 1e-10 relative error) without any `f32` divisions.
    let inv_norm = if norm2 > 0.5 && norm2 < 1.5 {
        let half_norm2 = 0.5 * norm2;
        let y1 = 1.5 - half_norm2;
        y1 * (1.5 - half_norm2 * y1 * y1)
    } else {
        inv_sqrt_slow(norm2)
    };
    (s * inv_norm, c * inv_norm)
}

/// Returns `(sin(theta), cos(theta))`.
#[inline]
pub fn sin_cos(theta: f32) -> (f32, f32) {
    sin_cos_wrapped(wrap(theta))
}

#[cfg(test)]
mod tests {
    use super::{inv_sqrt_slow, sin_cos, sin_cos_wrapped};
    use crate::scalar::PI;

    #[test]
    fn sin_cos_wrapped_matches_unit_circle_and_division_reference() {
        for i in -10_000_i32..=10_000 {
            let theta = (i as f32) * (PI / 10_000.5);
            let (s, c) = sin_cos_wrapped(theta);
            assert!(
                (s * s + c * c - 1.0).abs() < 1.0e-6,
                "non-unit norm at {theta}: s={s}, c={c}"
            );

            let (raw_s, raw_c) = micromath::F32Ext::sin_cos(theta);
            let inv_ref = inv_sqrt_slow(raw_s * raw_s + raw_c * raw_c);
            let ref_s = raw_s * inv_ref;
            let ref_c = raw_c * inv_ref;
            assert!((s - ref_s).abs() < 5.0e-7, "sin mismatch at {theta}");
            assert!((c - ref_c).abs() < 5.0e-7, "cos mismatch at {theta}");
            assert_eq!(sin_cos(theta), (s, c));
        }
    }
}
