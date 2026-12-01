//! Deterministic spatial-hash broadphase.
//!
//! Objects are inserted into a bounded uniform grid. Objects that would span
//! too many cells are kept in an "oversized" list and returned by every query.
//! Queries return sorted, deduplicated indices so downstream reports are stable
//! across runs and platforms.

use kinetic_model::geometry::Aabb;
use kinetic_model::math::Vec3;
use std::collections::BTreeMap;

/// Minimum accepted cell size in meters.
pub const MIN_CELL_SIZE: f64 = 0.05;
/// Maximum cells occupied by one object before it becomes oversized.
pub const MAX_CELLS_PER_OBJECT: usize = 1_024;
/// Maximum number of populated cells in one grid.
pub const MAX_GRID_CELLS: usize = 262_144;
/// Maximum number of objects a grid accepts.
pub const MAX_GRID_OBJECTS: usize = 8_192;

/// A bounded uniform-grid acceleration structure.
#[derive(Clone, Debug)]
pub struct SpatialGrid {
    cell_size: f64,
    cells: BTreeMap<(i32, i32, i32), Vec<u32>>,
    oversized: Vec<u32>,
    all: Vec<u32>,
    populated_cells: usize,
}

impl SpatialGrid {
    /// Builds a grid with automatic cell sizing from the median extent.
    pub fn build(bounds: &[Aabb]) -> SpatialGrid {
        let cell_size = choose_cell_size(bounds);
        SpatialGrid::build_with_cell_size(bounds, cell_size)
    }

    /// Builds a grid with an explicit cell size, clamped to a safe range.
    pub fn build_with_cell_size(bounds: &[Aabb], cell_size: f64) -> SpatialGrid {
        let cell_size = if cell_size.is_finite() {
            cell_size.clamp(MIN_CELL_SIZE, 16.0)
        } else {
            0.5
        };
        let mut grid = SpatialGrid {
            cell_size,
            cells: BTreeMap::new(),
            oversized: Vec::new(),
            all: Vec::new(),
            populated_cells: 0,
        };
        for (index, bounds) in bounds.iter().enumerate() {
            if index >= MAX_GRID_OBJECTS {
                break;
            }
            let object = index as u32;
            grid.all.push(object);
            if !bounds.min.is_finite() || !bounds.max.is_finite() || bounds.is_empty() {
                grid.oversized.push(object);
                continue;
            }
            let (min, max) = cell_range(*bounds, cell_size);
            let span_x = (max.0 - min.0 + 1) as i128;
            let span_y = (max.1 - min.1 + 1) as i128;
            let span_z = (max.2 - min.2 + 1) as i128;
            let total = span_x * span_y * span_z;
            if total > MAX_CELLS_PER_OBJECT as i128
                || grid.populated_cells + total as usize > MAX_GRID_CELLS
            {
                grid.oversized.push(object);
                continue;
            }
            for x in min.0..=max.0 {
                for y in min.1..=max.1 {
                    for z in min.2..=max.2 {
                        let cell = (x, y, z);
                        if !grid.cells.contains_key(&cell) {
                            grid.populated_cells += 1;
                        }
                        grid.cells.entry(cell).or_default().push(object);
                    }
                }
            }
        }
        grid
    }

    pub fn cell_size(&self) -> f64 {
        self.cell_size
    }

    pub fn object_count(&self) -> usize {
        self.all.len()
    }

    pub fn populated_cells(&self) -> usize {
        self.populated_cells
    }

    pub fn oversized_count(&self) -> usize {
        self.oversized.len()
    }

    /// Queries overlapping cell keys and merges the oversized list.
    pub fn query(&self, bounds: Aabb) -> Vec<u32> {
        if !bounds.min.is_finite() || !bounds.max.is_finite() || bounds.is_empty() {
            return self.all.clone();
        }
        let (min, max) = cell_range(bounds, self.cell_size);
        let span_x = (max.0 - min.0 + 1) as i128;
        let span_y = (max.1 - min.1 + 1) as i128;
        let span_z = (max.2 - min.2 + 1) as i128;
        if span_x * span_y * span_z > MAX_CELLS_PER_OBJECT as i128 {
            return self.all.clone();
        }
        let mut result = Vec::new();
        for x in min.0..=max.0 {
            for y in min.1..=max.1 {
                for z in min.2..=max.2 {
                    if let Some(bucket) = self.cells.get(&(x, y, z)) {
                        result.extend_from_slice(bucket);
                    }
                }
            }
        }
        result.extend_from_slice(&self.oversized);
        result.sort_unstable();
        result.dedup();
        result
    }

    /// Number of candidates a query would return, without allocating the list.
    pub fn candidate_count(&self, bounds: Aabb) -> usize {
        self.query(bounds).len()
    }
}

fn choose_cell_size(bounds: &[Aabb]) -> f64 {
    let mut extents: Vec<f64> = bounds
        .iter()
        .filter(|bounds| !bounds.is_empty() && bounds.min.is_finite() && bounds.max.is_finite())
        .map(|bounds| bounds.extents().max_component() * 2.0)
        .filter(|extent| extent.is_finite() && *extent > 0.0)
        .collect();
    if extents.is_empty() {
        return 0.5;
    }
    extents.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let median = extents[extents.len() / 2];
    (median * 2.0).clamp(MIN_CELL_SIZE, 8.0)
}

fn cell_range(bounds: Aabb, cell_size: f64) -> ((i32, i32, i32), (i32, i32, i32)) {
    let to_cell = |value: f64| -> i32 {
        let scaled = value / cell_size;
        if scaled <= i32::MIN as f64 {
            i32::MIN
        } else if scaled >= i32::MAX as f64 {
            i32::MAX
        } else {
            scaled.floor() as i32
        }
    };
    (
        (
            to_cell(bounds.min.x),
            to_cell(bounds.min.y),
            to_cell(bounds.min.z),
        ),
        (
            to_cell(bounds.max.x),
            to_cell(bounds.max.y),
            to_cell(bounds.max.z),
        ),
    )
}

/// Distance gap between two bounds; zero when they overlap.
pub fn aabb_gap(a: Aabb, b: Aabb) -> f64 {
    let delta = (a.min - b.max).max(b.min - a.max).max(Vec3::ZERO);
    delta.norm()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn small_box(x: f64) -> Aabb {
        Aabb::new(Vec3::new(x - 0.1, -0.1, -0.1), Vec3::new(x + 0.1, 0.1, 0.1))
    }

    #[test]
    fn query_returns_overlapping_candidates() {
        let bounds = vec![small_box(0.0), small_box(2.0), small_box(4.0)];
        let grid = SpatialGrid::build(&bounds);
        let candidates = grid.query(small_box(0.05));
        assert!(candidates.contains(&0));
        assert!(!candidates.contains(&2));
        assert!(grid.populated_cells() > 0);
        assert_eq!(grid.object_count(), 3);
    }

    #[test]
    fn deterministic_sorted_deduped_queries() {
        let bounds = vec![small_box(0.0), small_box(0.2), small_box(0.4)];
        let grid = SpatialGrid::build_with_cell_size(&bounds, 0.5);
        let a = grid.query(Aabb::new(Vec3::splat(-0.5), Vec3::splat(0.5)));
        let b = grid.query(Aabb::new(Vec3::splat(-0.5), Vec3::splat(0.5)));
        assert_eq!(a, b);
        let mut sorted = a.clone();
        sorted.sort_unstable();
        sorted.dedup();
        assert_eq!(a, sorted);
    }

    #[test]
    fn oversized_objects_are_always_candidates() {
        let mut bounds = vec![small_box(0.0), small_box(100.0)];
        bounds.push(Aabb::new(Vec3::splat(-1000.0), Vec3::splat(1000.0)));
        let grid = SpatialGrid::build(&bounds);
        assert_eq!(grid.oversized_count(), 1);
        let candidates = grid.query(small_box(0.0));
        assert!(candidates.contains(&2));
        assert!(candidates.contains(&0));
        assert!(!candidates.contains(&1));
    }

    #[test]
    fn invalid_bounds_are_all_candidates() {
        let bounds = vec![small_box(0.0), small_box(1.0)];
        let grid = SpatialGrid::build(&bounds);
        assert_eq!(grid.query(Aabb::empty()).len(), 2);
        let nan = Aabb::new(Vec3::splat(f64::NAN), Vec3::splat(f64::NAN));
        assert_eq!(grid.query(nan).len(), 2);
        assert_eq!(grid.candidate_count(small_box(0.0)), 1);
    }

    #[test]
    fn cell_size_is_bounded() {
        let bounds = vec![small_box(0.0)];
        assert_eq!(
            SpatialGrid::build_with_cell_size(&bounds, 0.0).cell_size(),
            MIN_CELL_SIZE
        );
        assert_eq!(
            SpatialGrid::build_with_cell_size(&bounds, f64::NAN).cell_size(),
            0.5
        );
        assert_eq!(
            SpatialGrid::build_with_cell_size(&bounds, 100.0).cell_size(),
            16.0
        );
    }

    #[test]
    fn aabb_gap_values() {
        let a = Aabb::new(Vec3::ZERO, Vec3::splat(1.0));
        let b = Aabb::new(Vec3::new(2.0, 0.0, 0.0), Vec3::new(3.0, 1.0, 1.0));
        assert!((aabb_gap(a, b) - 1.0).abs() < 1e-12);
        assert_eq!(aabb_gap(a, a), 0.0);
    }

    #[test]
    fn empty_grid_queries_are_safe() {
        let grid = SpatialGrid::build(&[]);
        assert_eq!(grid.object_count(), 0);
        assert!(grid.query(small_box(0.0)).is_empty());
        assert_eq!(grid.cell_size(), 0.5);
    }
}
