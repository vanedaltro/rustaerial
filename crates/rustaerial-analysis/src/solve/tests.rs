use std::f64::consts::PI;

use super::*;

/// Equations from a function of the unknowns, which returns the objective.
struct Function<F>(F);

impl<F: FnMut(&[f64], &mut [f64]) -> f64> Equations for Function<F> {
    fn evaluate(&mut self, unknowns: &[f64], left: &mut [f64]) -> Option<f64> {
        let objective = self.0(unknowns, left);
        objective.is_finite().then_some(objective)
    }
}

fn unknown(start: f64, lower: f64, upper: f64) -> Unknown {
    Unknown { start, range: Range { lower, upper }, scale: 1.0 }
}

fn solve(
    unknowns: &[Unknown],
    equations: usize,
    function: impl FnMut(&[f64], &mut [f64]) -> f64,
) -> (Solver, Ending) {
    let mut solver = Solver::new(unknowns.len(), equations);
    let ending = solver.solve(&mut Function(function), unknowns, &Search::default());
    (solver, ending)
}

const FREE: f64 = f64::INFINITY;

#[test]
fn a_narrow_curved_valley_has_its_end_found() {
    // The function of Rosenbrock.
    let start = [unknown(-1.2, -FREE, FREE), unknown(1.0, -FREE, FREE)];
    let (solver, ending) = solve(&start, 2, |x, left| {
        left[0] = 10.0 * (x[1] - x[0] * x[0]);
        left[1] = 1.0 - x[0];
        0.0
    });
    assert!(ending.is_solved, "{ending:?}");
    assert!((solver.unknowns()[0] - 1.0).abs() < 1e-10);
    assert!((solver.unknowns()[1] - 1.0).abs() < 1e-10);
}

#[test]
fn scales_do_not_matter() {
    let start = [
        Unknown { start: 2e6, range: Range { lower: 0.0, upper: 1e8 }, scale: 1e6 },
        Unknown { start: 2e-6, range: Range { lower: 0.0, upper: 1e-3 }, scale: 1e-6 },
    ];
    let (solver, ending) = solve(&start, 2, |x, left| {
        left[0] = x[0] * 1e-6 + x[1] * 1e6 - 7.0;
        left[1] = x[0] * x[1] - 12.0;
        0.0
    });
    assert!(ending.is_solved, "{ending:?}");
    let found = [solver.unknowns()[0] * 1e-6, solver.unknowns()[1] * 1e6];
    assert!((found[0] * found[1] - 12.0).abs() < 1e-9 && (found[0] + found[1] - 7.0).abs() < 1e-9);
}

#[test]
fn a_limit_in_the_way_is_named_with_what_is_left() {
    // x + y = 5 is not possible with x <= 1 and y <= 2, and the nearest is both at the end.
    let start = [unknown(0.0, -1.0, 1.0), unknown(0.0, -2.0, 2.0), unknown(0.5, -1.0, 1.0)];
    let (solver, ending) = solve(&start, 2, |x, left| {
        left[0] = x[0] + 2.0 * x[1] - 8.0;
        left[1] = x[2];
        0.0
    });
    assert!(!ending.is_solved);
    assert_eq!(solver.unknowns()[..2], [1.0, 2.0]);
    assert!((solver.left()[0] + 3.0).abs() < 1e-12);
    assert_eq!([0, 1, 2].map(|unknown| solver.limit(unknown)), [Some(true), Some(true), None]);
    // The sum of squares falls with 2 * 3 * slope.
    assert!((solver.pressure(0) - 6.0).abs() < 1e-5);
    assert!((solver.pressure(1) - 12.0).abs() < 1e-5);
    assert_eq!(solver.pressure(2), 0.0);
    assert!((solver.slope(0, 1) - 2.0).abs() < 1e-6);
}

#[test]
fn another_start_finds_what_the_first_cannot() {
    // Near zero, a hollow ends the search. The only solution is at 4.
    let hollow = |x: f64| (x * x - 1.0) * 0.2 * (1.0 - (x - 4.0).abs().min(1.0)) + 1.0;
    let (solver, ending) = solve(&[unknown(0.0, -5.0, 5.0)], 1, |x, left| {
        left[0] = hollow(x[0]) - 4.0;
        0.0
    });
    assert!(ending.is_solved && ending.start > 0, "{ending:?} {:?}", solver.unknowns());
    assert!((hollow(solver.unknowns()[0]) - 4.0).abs() < 1e-9);
}

#[test]
fn the_best_of_many_solutions_is_chosen() {
    // The point of the sphere that is nearest to (2, 3, 6), which has the length 7.
    let free = unknown(0.3, -FREE, FREE);
    let (solver, ending) = solve(&[free; 3], 1, |x, left| {
        left[0] = x[0] * x[0] + x[1] * x[1] + x[2] * x[2] - 1.0;
        (x[0] - 2.0).powi(2) + (x[1] - 3.0).powi(2) + (x[2] - 6.0).powi(2)
    });
    assert!(ending.is_solved && ending.is_best, "{ending:?}");
    assert_eq!(ending.freedom, 2);
    for (found, right) in solver.unknowns().iter().zip([2.0, 3.0, 6.0]) {
        assert!((found - right / 7.0).abs() < 1e-6, "{found}");
    }
    assert!((ending.objective - 36.0).abs() < 1e-9);
}

#[test]
fn a_limit_ends_the_way_to_the_best() {
    // x + y + z = 3 with the least x^2 + y^2 + 4 z^2, but x is at most 1.
    let start = [unknown(0.0, 0.0, 1.0), unknown(0.0, 0.0, 9.0), unknown(3.0, 0.0, 9.0)];
    let (solver, ending) = solve(&start, 1, |x, left| {
        left[0] = x[0] + x[1] + x[2] - 3.0;
        x[0] * x[0] + x[1] * x[1] + 4.0 * x[2] * x[2]
    });
    assert!(ending.is_solved && ending.is_best, "{ending:?}");
    for (found, right) in solver.unknowns().iter().zip([1.0, 1.6, 0.4]) {
        assert!((found - right).abs() < 1e-6, "{:?}", solver.unknowns());
    }
}

#[test]
fn a_start_at_the_wrong_limit_is_left() {
    let start = [unknown(0.0, 0.0, 9.0), unknown(2.0, 0.0, 9.0)];
    let (solver, ending) = solve(&start, 1, |x, left| {
        left[0] = x[0] + x[1] - 2.0;
        (x[0] - 1.5).powi(2)
    });
    assert!(ending.is_best, "{ending:?}");
    assert!((solver.unknowns()[0] - 1.5).abs() < 1e-6, "{:?}", solver.unknowns());
}

#[test]
fn nothing_breaks_it() {
    let start = [unknown(0.0, -PI, PI), unknown(f64::NAN, -FREE, FREE), unknown(1.0, 1.0, 1.0)];
    let count = [1, 2, 5];
    for equations in count {
        let (_, ending) = solve(&start, equations, |_, left| {
            left.fill(f64::NAN);
            0.0
        });
        assert!(!ending.is_solved);
        let (_, ending) = solve(&start, equations, |x, left| {
            left.fill((x[0] - 20.0).sqrt());
            f64::NAN
        });
        assert!(!ending.is_solved);
        // Equations that do not depend on anything.
        let (_, ending) = solve(&start, equations, |_, left| {
            left.fill(1.0);
            0.0
        });
        assert!(!ending.is_solved);
    }
    let (_, ending) = solve(&[], 0, |_, _| 0.0);
    assert!(ending.is_solved);
}

#[test]
fn the_same_input_gives_the_same_result() {
    let start = [unknown(0.3, -2.0, 2.0), unknown(0.3, -2.0, 2.0)];
    let run = || {
        solve(&start, 1, |x, left| {
            left[0] = (x[0] * 3.0).sin() + x[1] - 0.2;
            x[0] * x[0] + (x[1] - 1.0).powi(2)
        })
    };
    let (one, other) = (run(), run());
    assert_eq!(one.1, other.1);
    assert_eq!(one.0.unknowns(), other.0.unknowns());
}

#[test]
fn the_best_place_can_be_a_corner() {
    // Along x + y = 1 the objective falls towards x = 0.3 from both sides, and has a corner there,
    // at which one of the equations has one too.
    let start = [unknown(0.9, -FREE, FREE), unknown(0.0, -FREE, FREE), unknown(0.0, -FREE, FREE)];
    let (solver, ending) = solve(&start, 2, |x, left| {
        let bent = (x[0] - 0.3).abs();
        left[0] = x[0] + x[1] - 1.0;
        left[1] = x[2] - 3.0 * bent - 0.5 * (x[0] - 0.3);
        5.0 + x[2] + x[1] * x[1] * 0.1
    });
    assert!(ending.is_solved && ending.is_best, "{ending:?}");
    assert_eq!(ending.freedom, 1);
    assert!((solver.unknowns()[0] - 0.3).abs() < 1e-6, "{:?}", solver.unknowns());
}
