//! Angle wrappers and wrapping helpers.

use crate::scalar::{PI, TAU};
use crate::units::{RadPerSec, Radians};

/// Electrical mapping direction between positive mechanical and electrical motion.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum ElectricalDirection {
    /// Positive mechanical rotation advances positive electrical angle.
    #[default]
    Positive,
    /// Positive mechanical rotation advances negative electrical angle.
    Negative,
}

impl ElectricalDirection {
    /// Returns the signed scale factor for this direction.
    #[inline]
    pub const fn signum(self) -> f32 {
        match self {
            Self::Positive => 1.0,
            Self::Negative => -1.0,
        }
    }
}

/// Electrical angle in radians, wrapped into `[-pi, pi)` by construction.
#[derive(Clone, Copy, Debug, PartialEq, PartialOrd, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ElectricalAngle(pub Radians);

impl ElectricalAngle {
    /// Creates a new electrical angle.
    #[inline]
    pub fn new(value: f32) -> Self {
        Self(Radians::new(wrap(value)))
    }

    /// Creates a new electrical angle from a `Radians` wrapper.
    #[inline]
    pub fn from_radians(value: Radians) -> Self {
        Self::new(value.get())
    }

    /// Returns the wrapped scalar value.
    #[inline]
    pub const fn get(self) -> f32 {
        self.0.get()
    }

    /// Returns the underlying `Radians` wrapper.
    #[inline]
    pub const fn radians(self) -> Radians {
        self.0
    }
}

/// Wrapped mechanical angle in radians, normalized to `[-pi, pi)` by construction.
#[derive(Clone, Copy, Debug, PartialEq, PartialOrd, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct MechanicalAngle(pub Radians);

impl MechanicalAngle {
    /// Creates a new wrapped mechanical angle.
    #[inline]
    pub fn new(value: f32) -> Self {
        Self(Radians::new(wrap(value)))
    }

    /// Creates a new wrapped mechanical angle from a `Radians` wrapper.
    #[inline]
    pub fn from_radians(value: Radians) -> Self {
        Self::new(value.get())
    }

    /// Returns the wrapped scalar value.
    #[inline]
    pub const fn get(self) -> f32 {
        self.0.get()
    }

    /// Returns the underlying `Radians` wrapper.
    #[inline]
    pub const fn radians(self) -> Radians {
        self.0
    }
}

/// Continuous mechanical angle in radians.
#[derive(Clone, Copy, Debug, PartialEq, PartialOrd, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ContinuousMechanicalAngle(pub Radians);

impl ContinuousMechanicalAngle {
    /// Creates a new mechanical angle.
    #[inline]
    pub const fn new(value: f32) -> Self {
        Self(Radians::new(value))
    }

    /// Creates a new mechanical angle from a `Radians` wrapper.
    #[inline]
    pub const fn from_radians(value: Radians) -> Self {
        Self(value)
    }

    /// Returns the scalar value.
    #[inline]
    pub const fn get(self) -> f32 {
        self.0.get()
    }

    /// Returns the underlying `Radians` wrapper.
    #[inline]
    pub const fn radians(self) -> Radians {
        self.0
    }

    /// Returns the angle wrapped into `[-pi, pi)`.
    #[inline]
    pub fn wrapped(self) -> MechanicalAngle {
        MechanicalAngle::new(self.get())
    }
}

impl From<Radians> for ElectricalAngle {
    #[inline]
    fn from(value: Radians) -> Self {
        Self::from_radians(value)
    }
}

impl From<ElectricalAngle> for Radians {
    #[inline]
    fn from(value: ElectricalAngle) -> Self {
        value.radians()
    }
}

impl From<Radians> for ContinuousMechanicalAngle {
    #[inline]
    fn from(value: Radians) -> Self {
        Self::from_radians(value)
    }
}

impl From<ContinuousMechanicalAngle> for Radians {
    #[inline]
    fn from(value: ContinuousMechanicalAngle) -> Self {
        value.radians()
    }
}

impl From<Radians> for MechanicalAngle {
    #[inline]
    fn from(value: Radians) -> Self {
        Self::from_radians(value)
    }
}

impl From<MechanicalAngle> for Radians {
    #[inline]
    fn from(value: MechanicalAngle) -> Self {
        value.radians()
    }
}

impl From<MechanicalAngle> for ContinuousMechanicalAngle {
    #[inline]
    fn from(value: MechanicalAngle) -> Self {
        Self::from_radians(value.radians())
    }
}

impl From<ContinuousMechanicalAngle> for MechanicalAngle {
    #[inline]
    fn from(value: ContinuousMechanicalAngle) -> Self {
        value.wrapped()
    }
}

/// Reciprocal of `TAU` (`1 / (2 * pi)`), exact `f32` bit pattern.
const INV_TAU: f32 = f32::from_bits(0x3e22_f983);
/// Exact 10-bit high part of `TAU` (`6.28125_f32`) for Cody-Waite range reduction.
const TAU_HI: f32 = f32::from_bits(0x40c9_0000);
/// Exact low part of `TAU` (`TAU - TAU_HI`), so `TAU_HI + TAU_LO == TAU` with zero residual.
const TAU_LO: f32 = f32::from_bits(0x3afd_b000);
/// Upper magnitude bound for the Cody-Waite fast path (`|k| <= 1591`, keeping `k * TAU_HI`
/// and `k * TAU_LO` exact in `f32`).
const WRAP_FAST_LIMIT: f32 = 10_000.0;

#[cold]
#[inline(never)]
fn wrap_slow(x: f32) -> f32 {
    let mut y = x % TAU;
    if y >= PI {
        y -= TAU;
    }
    if y < -PI {
        y += TAU;
    }
    y
}

/// Wraps an angle into the canonical interval `[-pi, pi)`.
#[inline]
pub fn wrap(x: f32) -> f32 {
    let ax = x.abs();
    if ax < PI {
        return x;
    }
    if ax < WRAP_FAST_LIMIT {
        let k = ((x * INV_TAU) as i32) as f32;
        let mut r = (x - k * TAU_HI) - k * TAU_LO;
        if r >= TAU {
            r -= TAU;
        }
        if r <= -TAU {
            r += TAU;
        }
        if r >= PI {
            r -= TAU;
        }
        if r < -PI {
            r += TAU;
        }
        return r;
    }
    wrap_slow(x)
}

/// Returns the shortest signed delta from `from` to `to` in `[-pi, pi)`.
#[inline]
pub fn shortest_angle_delta(from: f32, to: f32) -> f32 {
    wrap(to - from)
}

/// Converts a mechanical angle to an electrical angle using `pole_pairs`.
///
/// When `pole_pairs == 0`, returns zero and triggers a debug assertion in
/// debug builds because the conversion domain is invalid.
#[inline]
pub fn mechanical_to_electrical(
    theta_mech: ContinuousMechanicalAngle,
    pole_pairs: u32,
) -> ElectricalAngle {
    debug_assert!(pole_pairs > 0, "pole_pairs must be non-zero");
    if pole_pairs == 0 {
        return ElectricalAngle::new(0.0);
    }
    ElectricalAngle::from_radians(theta_mech.radians() * pole_pairs as f32)
}

/// Converts a mechanical angle to an electrical angle using `pole_pairs` and
/// the configured electrical mapping direction.
#[inline]
pub fn mechanical_to_electrical_with_direction(
    theta_mech: ContinuousMechanicalAngle,
    pole_pairs: u32,
    direction: ElectricalDirection,
) -> ElectricalAngle {
    let sign = direction.signum();
    ElectricalAngle::new(mechanical_to_electrical(theta_mech, pole_pairs).get() * sign)
}

/// Converts mechanical rotor speed into electrical angular velocity using
/// `pole_pairs` and the configured electrical mapping direction.
#[inline]
pub fn mechanical_velocity_to_electrical(
    mechanical_velocity: RadPerSec,
    pole_pairs: u32,
    direction: ElectricalDirection,
) -> RadPerSec {
    debug_assert!(pole_pairs > 0, "pole_pairs must be non-zero");
    if pole_pairs == 0 {
        return RadPerSec::ZERO;
    }
    RadPerSec::new(mechanical_velocity.get() * pole_pairs as f32 * direction.signum())
}

/// Converts a wrapped electrical angle to a wrapped mechanical angle using `pole_pairs`.
///
/// When `pole_pairs == 0`, returns zero and triggers a debug assertion in
/// debug builds because the conversion domain is invalid.
#[inline]
pub fn electrical_to_mechanical(theta_elec: ElectricalAngle, pole_pairs: u32) -> MechanicalAngle {
    debug_assert!(pole_pairs > 0, "pole_pairs must be non-zero");
    if pole_pairs == 0 {
        return MechanicalAngle::new(0.0);
    }
    MechanicalAngle::from_radians(theta_elec.radians() / pole_pairs as f32)
}

#[cfg(test)]
mod tests {
    use super::{
        ContinuousMechanicalAngle, ElectricalAngle, ElectricalDirection, MechanicalAngle,
        electrical_to_mechanical, mechanical_to_electrical,
        mechanical_to_electrical_with_direction, mechanical_velocity_to_electrical,
        shortest_angle_delta, wrap,
    };
    use crate::scalar::{PI, TAU};
    use crate::units::{RadPerSec, Radians};

    fn approx_eq(a: f32, b: f32) {
        assert!((a - b).abs() < 1.0e-6, "{a} != {b}");
    }

    #[test]
    fn wrap_helpers_match_expected_intervals() {
        approx_eq(wrap(3.5 * PI), -0.5 * PI);
        approx_eq(wrap(-3.5 * PI), 0.5 * PI);
        approx_eq(wrap(2.25 * TAU), 0.25 * TAU);
    }

    #[test]
    fn wrap_fast_path_matches_rem_reference_exactly() {
        fn wrap_ref(x: f32) -> f32 {
            let mut y = x % TAU;
            if y >= PI {
                y -= TAU;
            }
            if y < -PI {
                y += TAU;
            }
            y
        }

        let specials = [
            0.0_f32,
            -0.0,
            PI,
            -PI,
            f32::from_bits(PI.to_bits() - 1),
            f32::from_bits(PI.to_bits() + 1),
            -f32::from_bits(PI.to_bits() - 1),
            -f32::from_bits(PI.to_bits() + 1),
            TAU,
            -TAU,
            2.0 * TAU,
            -2.0 * TAU,
            100.0 * TAU,
            -100.0 * TAU,
            9_999.9,
            -9_999.9,
            10_000.0,
            -10_000.0,
            100_000.5,
            -100_000.5,
        ];
        for x in specials {
            let got = wrap(x);
            let expected = wrap_ref(x);
            assert!(
                got == expected && (got == 0.0 || got.to_bits() == expected.to_bits()),
                "mismatch at {x}: got {got} ({:#010x}) != expected {expected} ({:#010x})",
                got.to_bits(),
                expected.to_bits()
            );
        }

        assert!(wrap(f32::NAN).is_nan());
        assert!(wrap(f32::INFINITY).is_nan());
        assert!(wrap(f32::NEG_INFINITY).is_nan());

        // Dense sweep across the Cody-Waite fast-path domain.
        for i in -50_000_i32..=50_000 {
            let x = (i as f32) * 0.199_97;
            let got = wrap(x);
            let expected = wrap_ref(x);
            assert!(
                got == expected && (got == 0.0 || got.to_bits() == expected.to_bits()),
                "mismatch at {x}: got {got} ({:#010x}) != expected {expected} ({:#010x})",
                got.to_bits(),
                expected.to_bits()
            );
        }
    }

    #[test]
    fn shortest_delta_uses_wrapped_difference() {
        approx_eq(shortest_angle_delta(0.9 * PI, -0.9 * PI), -1.8 * PI + TAU);
    }

    #[test]
    fn mechanical_and_electrical_conversion_is_explicit() {
        let mech = ContinuousMechanicalAngle::new(1.25);
        let elec = mechanical_to_electrical(mech, 7);

        approx_eq(elec.get(), wrap(8.75));
        approx_eq(
            electrical_to_mechanical(elec, 7).get(),
            MechanicalAngle::new(wrap(8.75) / 7.0).get(),
        );
        approx_eq(ElectricalAngle::new(4.0 * PI).get(), 0.0);
        assert_eq!(
            ElectricalAngle::from_radians(Radians::new(1.0)).radians(),
            Radians::new(1.0)
        );
        approx_eq(MechanicalAngle::new(4.0 * PI).get(), 0.0);
        approx_eq(ContinuousMechanicalAngle::new(4.0 * PI).get(), 4.0 * PI);
        approx_eq(
            ContinuousMechanicalAngle::new(4.0 * PI).wrapped().get(),
            0.0,
        );
    }

    #[test]
    fn direction_aware_conversion_applies_sign() {
        let mech = ContinuousMechanicalAngle::new(1.25);
        let positive =
            mechanical_to_electrical_with_direction(mech, 7, ElectricalDirection::Positive);
        let negative =
            mechanical_to_electrical_with_direction(mech, 7, ElectricalDirection::Negative);

        approx_eq(positive.get(), wrap(8.75));
        approx_eq(negative.get(), wrap(-8.75));
        approx_eq(
            mechanical_velocity_to_electrical(
                RadPerSec::new(2.0),
                7,
                ElectricalDirection::Negative,
            )
            .get(),
            -14.0,
        );
    }
}
