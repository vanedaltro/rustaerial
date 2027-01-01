//! Airspeeds that instruments show.

use rustaerial_math::Real;

/// Pressure and density of the standard atmosphere at sea level.
const PRESSURE: f64 = 101_325.0;
const DENSITY: f64 = PRESSURE * 28.9644 / (8314.32 * 288.15);

/// The speed that gives this dynamic pressure at sea level.
pub(super) fn equivalent<T: Real>(dynamic_pressure: T) -> T {
    (dynamic_pressure * T::from_f64(2.0 / DENSITY)).sqrt()
}

/// The speed that an ideal airspeed indicator shows: one that measures how much the
/// pressure in a tube against the flow is above that of the air, and that was calibrated at
/// sea level.
///
/// L. J. Clancy, *Aerodynamics*, Pitman 1975, sections 3.12 and 11.9: the flow in the
/// tube stops without losses, above the speed of sound behind a shock (Rayleigh's formula).
pub(super) fn calibrated<T: Real>(mach: T, pressure: T) -> T {
    let sound = T::from_f64((1.4 * PRESSURE / DENSITY).sqrt());
    let rise = pressure_rise(mach) * pressure * T::from_f64(1.0 / PRESSURE);
    sound * mach_of_rise(rise)
}

/// The Mach number at which an ideal airspeed indicator shows this speed in m/s, where the
/// air has this pressure in Pa.
///
/// ```
/// // 250 knots at the pressure of 30,000 ft.
/// let mach = rustaerial_flight::mach_of_calibrated(128.6_f64, 30_090.0);
/// assert!((mach - 0.668).abs() < 2e-3);
/// ```
#[must_use]
pub fn mach_of_calibrated<T: Real>(speed: T, pressure: T) -> T {
    let sound = T::from_f64((1.4 * PRESSURE / DENSITY).sqrt());
    mach_of_rise(pressure_rise(speed / sound) * T::from_f64(PRESSURE) / pressure)
}

/// How much the pressure in the tube is above that of the air, as a share of the latter.
fn pressure_rise<T: Real>(mach: T) -> T {
    let n = T::from_f64;
    let square = mach * mach;
    if mach < T::ONE {
        return (T::ONE + n(0.2) * square).powf(n(3.5)) - T::ONE;
    }
    let shock = n(6.0) / (n(7.0) * square - T::ONE);
    (n(1.2) * square).powf(n(3.5)) * shock * shock * shock.sqrt() - T::ONE
}

/// The Mach number that gives this rise.
fn mach_of_rise<T: Real>(rise: T) -> T {
    let n = T::from_f64;
    let ratio = rise + T::ONE;
    let slow = (n(5.0) * (ratio.powf(n(1.0 / 3.5)) - T::ONE)).sqrt();
    if slow < T::ONE {
        return slow;
    }
    // Solved for the first square of the Mach number. What is left of it on the right side
    // changes little, so each round adds at least a digit.
    let mut square = slow * slow;
    for _ in 0..20 {
        let shock = n(6.0) / (n(7.0) - T::ONE / square);
        // ratio = 1.2^3.5 M^2 (6 / (7 - 1/M^2))^2.5
        square = ratio / (n(1.892_929_158_737_854) * shock * shock * shock.sqrt());
    }
    square.sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn at_sea_level_the_calibrated_airspeed_is_the_true_one() {
        let sound = (1.4 * PRESSURE / DENSITY).sqrt();
        for mach in [0.0, 1e-3, 0.3, 0.999, 1.0, 1.001, 1.5, 3.0, 10.0] {
            let speed = calibrated(mach, PRESSURE) / sound;
            assert!((speed - mach).abs() < 1e-7 * (1.0 + mach), "{mach}: {speed}");
        }
    }

    #[test]
    fn both_formulas_agree_at_the_speed_of_sound() {
        let below = pressure_rise(1.0 - 1e-12_f64);
        assert!((below - pressure_rise(1.0)).abs() < 1e-10);
    }
}
