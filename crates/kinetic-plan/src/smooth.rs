//! Path smoothing: deterministic random shortcuts and validated corner
//! blending. Every candidate is checked against the same collision space as the
//! planner; smoothing never returns an unvalidated edge.

use crate::error::PlanError;
use crate::space::MotionSpace;
use kinetic_model::math::wrap_angle;
use kinetic_model::rng::Rng;

/// Smoothing options.
#[derive(Clone, Debug)]
pub struct SmoothOptions {
    pub max_iterations: usize,
    pub seed: u64,
    pub edge_resolution: f64,
    /// Blend radius at corners, in configuration-space units.
    pub blend_radius: f64,
    /// Samples generated per blended corner.
    pub blend_steps: usize,
}

impl Default for SmoothOptions {
    fn default() -> SmoothOptions {
        SmoothOptions {
            max_iterations: 240,
            seed: 0x534d_4f4f_5448,
            edge_resolution: 0.03,
            blend_radius: 0.12,
            blend_steps: 5,
        }
    }
}

impl SmoothOptions {
    fn sanitized(self) -> SmoothOptions {
        SmoothOptions {
            max_iterations: self.max_iterations.min(100_000),
            seed: self.seed,
            edge_resolution: if self.edge_resolution.is_finite() && self.edge_resolution > 0.0 {
                self.edge_resolution.clamp(1e-3, 1.0)
            } else {
                0.03
            },
            blend_radius: if self.blend_radius.is_finite() {
                self.blend_radius.clamp(1e-4, 2.0)
            } else {
                0.12
            },
            blend_steps: self.blend_steps.clamp(1, 16),
        }
    }
}

/// Result of smoothing a path.
#[derive(Clone, Debug)]
pub struct SmoothResult {
    pub path: Vec<Vec<f64>>,
    pub shortcuts: usize,
    pub blends: usize,
    pub valid: bool,
    pub original_waypoints: usize,
}

/// Removes redundant waypoints using random shortcut attempts.
pub fn shortcut_path(
    space: &mut dyn MotionSpace,
    path: &[Vec<f64>],
    options: SmoothOptions,
) -> SmoothResult {
    let options = options.sanitized();
    let original_waypoints = path.len();
    if path.len() <= 2 {
        let valid = !path.is_empty() && space.path_is_valid(path, options.edge_resolution);
        return SmoothResult {
            path: path.to_vec(),
            shortcuts: 0,
            blends: 0,
            valid,
            original_waypoints,
        };
    }
    let mut current = path.to_vec();
    let mut rng = Rng::new(options.seed);
    let mut shortcuts = 0usize;
    for _ in 0..options.max_iterations {
        if current.len() <= 2 {
            break;
        }
        let first = rng.index(current.len() - 2);
        let max_second = (current.len() - 1).min(first + 20);
        if max_second <= first {
            continue;
        }
        let second = first + 1 + rng.index(max_second - first);
        if second >= current.len() {
            continue;
        }
        if !space.edge_is_valid(&current[first], &current[second], options.edge_resolution) {
            continue;
        }
        let mut next = Vec::with_capacity(current.len() - (second - first - 1));
        next.extend_from_slice(&current[..=first]);
        next.extend_from_slice(&current[second..]);
        current = next;
        shortcuts += 1;
    }
    let valid = space.path_is_valid(&current, options.edge_resolution);
    if !valid {
        return SmoothResult {
            path: path.to_vec(),
            shortcuts: 0,
            blends: 0,
            valid: space.path_is_valid(path, options.edge_resolution),
            original_waypoints,
        };
    }
    SmoothResult {
        path: current,
        shortcuts,
        blends: 0,
        valid,
        original_waypoints,
    }
}

fn blend_point(space: &dyn MotionSpace, a: &[f64], b: &[f64], c: &[f64], t: f64) -> Vec<f64> {
    let one_minus = 1.0 - t;
    let mut point = vec![0.0; space.dimension()];
    for index in 0..space.dimension() {
        let pa = a.get(index).copied().unwrap_or(0.0);
        let pb = b.get(index).copied().unwrap_or(pa);
        let pc = c.get(index).copied().unwrap_or(pb);
        let mut delta_ab = pb - pa;
        let mut delta_bc = pc - pb;
        if space.is_periodic(index) {
            delta_ab = wrap_angle(delta_ab);
            delta_bc = wrap_angle(delta_bc);
        }
        let value = one_minus * one_minus * pa
            + 2.0 * one_minus * t * (pa + delta_ab)
            + t * t * (pa + delta_ab + delta_bc);
        point[index] = if space.is_periodic(index) {
            wrap_angle(value)
        } else {
            value
        };
    }
    point
}

/// Smooths corners with quadratic blends, validating every generated segment.
pub fn blend_path(
    space: &mut dyn MotionSpace,
    path: &[Vec<f64>],
    options: SmoothOptions,
) -> SmoothResult {
    let options = options.sanitized();
    let original_waypoints = path.len();
    if path.len() < 3 {
        let valid = !path.is_empty() && space.path_is_valid(path, options.edge_resolution);
        return SmoothResult {
            path: path.to_vec(),
            shortcuts: 0,
            blends: 0,
            valid,
            original_waypoints,
        };
    }
    let mut current = path.to_vec();
    let mut blends = 0usize;
    for _pass in 0..3 {
        let mut next: Vec<Vec<f64>> = Vec::with_capacity(current.len() + 8);
        next.push(current[0].clone());
        let mut changed = false;
        for index in 1..current.len().saturating_sub(1) {
            let a = &current[index - 1];
            let b = &current[index];
            let c = &current[index + 1];
            let ab = space.distance(a, b);
            let bc = space.distance(b, c);
            let radius = options.blend_radius.min(ab * 0.45).min(bc * 0.45);
            if !radius.is_finite() || radius <= 1e-5 {
                next.push(b.clone());
                continue;
            }
            let mut p1 = vec![0.0; space.dimension()];
            let mut p2 = vec![0.0; space.dimension()];
            space.interpolate(a, b, 1.0 - radius / ab, &mut p1);
            space.interpolate(b, c, radius / bc, &mut p2);
            let mut curve = Vec::with_capacity(options.blend_steps + 2);
            curve.push(p1.clone());
            for step in 1..options.blend_steps {
                let t = step as f64 / options.blend_steps as f64;
                curve.push(blend_point(space, &p1, b, &p2, t));
            }
            curve.push(p2.clone());
            let mut valid = true;
            for window in curve.windows(2) {
                if !space.edge_is_valid(&window[0], &window[1], options.edge_resolution) {
                    valid = false;
                    break;
                }
            }
            if valid {
                next.extend(curve);
                blends += 1;
                changed = true;
            } else {
                next.push(b.clone());
            }
        }
        next.push(current[current.len() - 1].clone());
        current = next;
        if !changed {
            break;
        }
    }
    let valid = space.path_is_valid(&current, options.edge_resolution);
    if !valid {
        SmoothResult {
            path: path.to_vec(),
            shortcuts: 0,
            blends: 0,
            valid: space.path_is_valid(path, options.edge_resolution),
            original_waypoints,
        }
    } else {
        SmoothResult {
            path: current,
            shortcuts: 0,
            blends,
            valid,
            original_waypoints,
        }
    }
}

/// Shortcut then blend, returning the validated smoothed path.
pub fn smooth_path(
    space: &mut dyn MotionSpace,
    path: &[Vec<f64>],
    options: SmoothOptions,
) -> Result<SmoothResult, PlanError> {
    if path.is_empty() {
        return Err(PlanError::new("cannot smooth an empty path"));
    }
    let shortcut = shortcut_path(space, path, options.clone());
    let blended = blend_path(space, &shortcut.path, options);
    Ok(SmoothResult {
        shortcuts: shortcut.shortcuts,
        ..blended
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grid::GridSpace;

    fn wall_grid() -> GridSpace {
        GridSpace::from_rows(&[
            "..........",
            "..........",
            "..######..",
            "........#.",
            "........#.",
            "..######..",
            "..........",
        ])
        .expect("grid")
    }

    #[test]
    fn shortcuts_a_detoured_path() {
        let grid = wall_grid();
        let mut space = grid.clone();
        let path = vec![
            vec![0.0, 0.0],
            vec![2.0, 0.0],
            vec![4.0, 0.2],
            vec![6.0, 0.0],
            vec![8.0, 0.1],
            vec![9.0, 0.0],
            vec![9.0, 2.0],
            vec![9.0, 4.0],
            vec![9.0, 6.0],
        ];
        assert!(space.path_is_valid(&path, 0.02));
        let result = shortcut_path(
            &mut space,
            &path,
            SmoothOptions {
                edge_resolution: 0.02,
                max_iterations: 200,
                ..SmoothOptions::default()
            },
        );
        assert!(result.shortcuts > 0);
        assert!(result.path.len() < path.len());
        assert_eq!(result.path.first(), path.first());
        assert_eq!(result.path.last(), path.last());
        assert!(result.valid);
    }

    #[test]
    fn shortcut_never_crosses_wall() {
        let grid = wall_grid();
        let mut space = grid.clone();
        let detour = grid
            .plan_bfs((0, 0), (9, 6), false)
            .expect("reference path");
        let path: Vec<Vec<f64>> = detour
            .iter()
            .map(|(x, y)| grid.config_of_cell(*x, *y))
            .collect();
        let result = shortcut_path(
            &mut space,
            &path,
            SmoothOptions {
                edge_resolution: 0.02,
                max_iterations: 500,
                seed: 8,
                ..SmoothOptions::default()
            },
        );
        assert!(result.valid);
        assert!(space.path_is_valid(&result.path, 0.02));
    }

    #[test]
    fn blending_keeps_path_valid_and_endpoints() {
        let grid = GridSpace::open(10, 10).expect("grid");
        let mut space = grid.clone();
        let path = vec![
            vec![0.0, 0.0],
            vec![4.0, 0.0],
            vec![4.0, 4.0],
            vec![8.0, 4.0],
        ];
        let result = blend_path(
            &mut space,
            &path,
            SmoothOptions {
                edge_resolution: 0.02,
                blend_radius: 1.0,
                blend_steps: 5,
                ..SmoothOptions::default()
            },
        );
        assert!(result.valid);
        assert!(result.blends >= 2);
        assert!(result.path.len() > path.len());
        assert_eq!(result.path.first(), path.first());
        assert_eq!(result.path.last(), path.last());
        assert!(space.path_is_valid(&result.path, 0.02));
    }

    #[test]
    fn smooth_path_is_deterministic() {
        let grid = GridSpace::open(8, 8).expect("grid");
        let mut a = grid.clone();
        let mut b = grid;
        let path = vec![
            vec![0.0, 0.0],
            vec![3.0, 1.0],
            vec![5.0, 4.0],
            vec![7.0, 7.0],
        ];
        let options = SmoothOptions {
            seed: 77,
            ..SmoothOptions::default()
        };
        let first = smooth_path(&mut a, &path, options.clone()).expect("smooth");
        let second = smooth_path(&mut b, &path, options).expect("smooth");
        assert_eq!(first.path, second.path);
        assert_eq!(first.shortcuts, second.shortcuts);
    }

    #[test]
    fn empty_and_short_paths_are_handled() {
        let grid = GridSpace::open(5, 5).expect("grid");
        let mut space = grid;
        assert!(smooth_path(&mut space, &[], SmoothOptions::default()).is_err());
        let result = smooth_path(&mut space, &[vec![0.0, 0.0]], SmoothOptions::default())
            .expect("single point");
        assert_eq!(result.path.len(), 1);
        assert!(result.valid);
    }

    #[test]
    fn invalid_paths_are_not_smoothed_into_false_success() {
        let grid = GridSpace::from_rows(&["..#", "..#", "..#"]).expect("grid");
        let mut space = grid;
        let path = vec![vec![0.0, 0.0], vec![2.0, 0.0]];
        let result = shortcut_path(&mut space, &path, SmoothOptions::default());
        assert!(!result.valid);
        let blended = blend_path(&mut space, &path, SmoothOptions::default());
        assert!(!blended.valid);
    }
}
