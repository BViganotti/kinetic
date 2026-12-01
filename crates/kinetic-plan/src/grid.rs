//! A small 2D occupancy grid used as an independent reference planner and for
//! completeness experiments on solvable worlds.

use crate::error::PlanError;
use crate::space::MotionSpace;
use kinetic_model::rng::Rng;
use std::collections::VecDeque;

/// Maximum grid width or height.
pub const MAX_GRID_DIM: usize = 512;
/// Maximum number of cells.
pub const MAX_GRID_CELLS: usize = MAX_GRID_DIM * MAX_GRID_DIM;

/// A 2D occupancy grid. Cell coordinates are continuous configuration values
/// centered on integer cell indices.
#[derive(Clone, Debug, PartialEq)]
pub struct GridSpace {
    width: usize,
    height: usize,
    free: Vec<bool>,
    lower: [f64; 2],
    upper: [f64; 2],
}

impl GridSpace {
    /// Builds a grid from rows of `#` (blocked) and `.` (free) characters.
    pub fn from_rows(rows: &[&str]) -> Result<GridSpace, PlanError> {
        if rows.is_empty() {
            return Err(PlanError::new("grid needs at least one row"));
        }
        let height = rows.len();
        let width = rows[0].len();
        if width == 0 {
            return Err(PlanError::new("grid rows must not be empty"));
        }
        if width > MAX_GRID_DIM || height > MAX_GRID_DIM {
            return Err(PlanError::new(format!(
                "grid exceeds {} by {} cells",
                MAX_GRID_DIM, MAX_GRID_DIM
            )));
        }
        if rows.iter().any(|row| row.len() != width) {
            return Err(PlanError::new("grid rows must have equal length"));
        }
        let mut free = Vec::with_capacity(width * height);
        for (row_index, row) in rows.iter().enumerate() {
            for (column, byte) in row.bytes().enumerate() {
                match byte {
                    b'.' | b'S' | b'G' => free.push(true),
                    b'#' => free.push(false),
                    _ => {
                        return Err(PlanError::new(format!(
                            "invalid grid character at row {}, column {}",
                            row_index, column
                        )))
                    }
                }
            }
        }
        Ok(GridSpace {
            width,
            height,
            free,
            lower: [0.0, 0.0],
            upper: [(width - 1) as f64, (height - 1) as f64],
        })
    }

    /// Builds an open grid of the given dimensions.
    pub fn open(width: usize, height: usize) -> Result<GridSpace, PlanError> {
        if width == 0 || height == 0 || width > MAX_GRID_DIM || height > MAX_GRID_DIM {
            return Err(PlanError::new("invalid grid dimensions"));
        }
        Ok(GridSpace {
            width,
            height,
            free: vec![true; width * height],
            lower: [0.0, 0.0],
            upper: [(width - 1) as f64, (height - 1) as f64],
        })
    }

    /// Builds a random grid with the given wall probability. Start and goal
    /// corners are kept free.
    pub fn random(width: usize, height: usize, wall_probability: f64, seed: u64) -> Result<GridSpace, PlanError> {
        let mut grid = GridSpace::open(width, height)?;
        let mut rng = Rng::new(seed);
        let probability = if wall_probability.is_finite() {
            wall_probability.clamp(0.0, 1.0)
        } else {
            0.0
        };
        for index in 0..grid.free.len() {
            grid.free[index] = !rng.chance(probability);
        }
        let corners = [
            (0, 0),
            (width - 1, 0),
            (0, height - 1),
            (width - 1, height - 1),
        ];
        for (x, y) in corners {
            grid.set_free(x, y, true);
        }
        Ok(grid)
    }

    pub fn width(&self) -> usize {
        self.width
    }

    pub fn height(&self) -> usize {
        self.height
    }

    pub fn cell_count(&self) -> usize {
        self.free.len()
    }

    pub fn free_count(&self) -> usize {
        self.free.iter().filter(|free| **free).count()
    }

    pub fn in_bounds(&self, x: isize, y: isize) -> bool {
        x >= 0 && y >= 0 && (x as usize) < self.width && (y as usize) < self.height
    }

    pub fn is_free(&self, x: usize, y: usize) -> bool {
        if x >= self.width || y >= self.height {
            return false;
        }
        self.free[y * self.width + x]
    }

    pub fn set_free(&mut self, x: usize, y: usize, value: bool) {
        if x < self.width && y < self.height {
            self.free[y * self.width + x] = value;
        }
    }

    pub fn config_of_cell(&self, x: usize, y: usize) -> Vec<f64> {
        vec![x as f64, y as f64]
    }

    pub fn cell_of(&self, q: &[f64]) -> Option<(usize, usize)> {
        if q.len() != 2 || q.iter().any(|value| !value.is_finite()) {
            return None;
        }
        let x = q[0].round();
        let y = q[1].round();
        if x < 0.0 || y < 0.0 || x >= self.width as f64 || y >= self.height as f64 {
            return None;
        }
        Some((x as usize, y as usize))
    }

    pub fn start_cell(&self) -> (usize, usize) {
        (0, 0)
    }

    pub fn goal_cell(&self) -> (usize, usize) {
        (self.width - 1, self.height - 1)
    }

    /// Breadth-first search over cells. This is an exact reference planner for
    /// the discretized grid and is used to judge sampling-planner completeness.
    pub fn plan_bfs(
        &self,
        start: (usize, usize),
        goal: (usize, usize),
        diagonal: bool,
    ) -> Option<Vec<(usize, usize)>> {
        if !self.is_free(start.0, start.1) || !self.is_free(goal.0, goal.1) {
            return None;
        }
        if start == goal {
            return Some(vec![start]);
        }
        let mut visited = vec![false; self.free.len()];
        let mut parent: Vec<Option<usize>> = vec![None; self.free.len()];
        let mut queue = VecDeque::new();
        let start_index = start.1 * self.width + start.0;
        let goal_index = goal.1 * self.width + goal.0;
        visited[start_index] = true;
        queue.push_back(start_index);
        let mut steps: Vec<(isize, isize)> = vec![(1, 0), (-1, 0), (0, 1), (0, -1)];
        if diagonal {
            steps.extend_from_slice(&[(1, 1), (1, -1), (-1, 1), (-1, -1)]);
        }
        while let Some(index) = queue.pop_front() {
            if index == goal_index {
                break;
            }
            let x = index % self.width;
            let y = index / self.width;
            for &(dx, dy) in &steps {
                let nx = x as isize + dx;
                let ny = y as isize + dy;
                if !self.in_bounds(nx, ny) {
                    continue;
                }
                let nx = nx as usize;
                let ny = ny as usize;
                if !self.is_free(nx, ny) {
                    continue;
                }
                if dx != 0 && dy != 0 {
                    // Do not cut through a blocked corner.
                    if !self.is_free((x as isize + dx) as usize, y)
                        || !self.is_free(x, (y as isize + dy) as usize)
                    {
                        continue;
                    }
                }
                let next = ny * self.width + nx;
                if visited[next] {
                    continue;
                }
                visited[next] = true;
                parent[next] = Some(index);
                queue.push_back(next);
            }
        }
        if !visited[goal_index] {
            return None;
        }
        let mut chain = Vec::new();
        let mut current = Some(goal_index);
        let mut guard = 0usize;
        while let Some(index) = current {
            chain.push((index % self.width, index / self.width));
            current = parent[index];
            guard += 1;
            if guard > self.free.len() {
                return None;
            }
        }
        chain.reverse();
        Some(chain)
    }

    /// BFS path converted to configuration values.
    pub fn plan_bfs_configs(
        &self,
        start: (usize, usize),
        goal: (usize, usize),
        diagonal: bool,
    ) -> Option<Vec<Vec<f64>>> {
        let cells = self.plan_bfs(start, goal, diagonal)?;
        Some(
            cells
                .iter()
                .map(|(x, y)| self.config_of_cell(*x, *y))
                .collect(),
        )
    }
}

impl MotionSpace for GridSpace {
    fn dimension(&self) -> usize {
        2
    }

    fn lower(&self) -> &[f64] {
        &self.lower
    }

    fn upper(&self) -> &[f64] {
        &self.upper
    }

    fn is_valid(&self, q: &[f64]) -> bool {
        match self.cell_of(q) {
            Some((x, y)) => self.is_free(x, y),
            None => false,
        }
    }

    fn sample(&mut self, rng: &mut Rng) -> Vec<f64> {
        vec![
            rng.range(0.0, (self.width.saturating_sub(1)) as f64),
            rng.range(0.0, (self.height.saturating_sub(1)) as f64),
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rooms() -> GridSpace {
        GridSpace::from_rows(&[
            "..........",
            ".####.###.",
            ".#....#.#.",
            ".#.##.#.#.",
            "...#..#...",
            ".###..#.#.",
            "......#.#.",
            ".####.###.",
            "..........",
        ])
        .expect("grid")
    }

    #[test]
    fn parsing_and_dimensions() {
        let grid = rooms();
        assert_eq!(grid.width(), 10);
        assert_eq!(grid.height(), 9);
        assert_eq!(grid.cell_count(), 90);
        assert!(grid.is_free(0, 0));
        assert!(!grid.is_free(1, 1));
        assert!(grid.free_count() < 90);
        assert!(grid.in_bounds(9, 8));
        assert!(!grid.in_bounds(-1, 0));
        assert!(GridSpace::from_rows(&[]).is_err());
        assert!(GridSpace::from_rows(&["..", "."]).is_err());
        assert!(GridSpace::from_rows(&["..", "x."]).is_err());
        assert!(GridSpace::open(0, 1).is_err());
    }

    #[test]
    fn configs_round_trip_to_cells() {
        let grid = rooms();
        let q = grid.config_of_cell(3, 4);
        assert_eq!(grid.cell_of(&q), Some((3, 4)));
        assert_eq!(grid.cell_of(&[3.4, 4.4]), Some((3, 4)));
        assert_eq!(grid.cell_of(&[-1.0, 0.0]), None);
        assert_eq!(grid.cell_of(&[]), None);
        assert!(!grid.is_valid(&[1.0, 1.0]));
        assert!(grid.is_valid(&[0.0, 0.0]));
    }

    #[test]
    fn bfs_finds_a_path() {
        let grid = GridSpace::open(5, 5).expect("grid");
        let path = grid.plan_bfs((0, 0), (4, 4), false).expect("path");
        assert_eq!(path.first(), Some(&(0, 0)));
        assert_eq!(path.last(), Some(&(4, 4)));
        assert_eq!(path.len(), 9);
        let diagonal = grid.plan_bfs((0, 0), (4, 4), true).expect("diagonal");
        assert!(diagonal.len() <= path.len());
        let configs = grid
            .plan_bfs_configs((0, 0), (4, 4), false)
            .expect("configs");
        assert!(grid.path_is_valid(&configs, 0.25));
    }

    #[test]
    fn bfs_reports_unreachable_cells() {
        let grid = GridSpace::from_rows(&[
            "..#",
            "..#",
            "..#",
        ])
        .expect("grid");
        assert_eq!(grid.plan_bfs((0, 0), (2, 0), false), None);
        assert_eq!(grid.plan_bfs((0, 0), (2, 0), true), None);
        assert_eq!(grid.plan_bfs((2, 0), (2, 2), false), None);
        assert_eq!(grid.plan_bfs((0, 0), (0, 0), false), Some(vec![(0, 0)]));
    }

    #[test]
    fn bfs_avoids_corner_cutting() {
        let grid = GridSpace::from_rows(&[
            ".#",
            "#.",
        ])
        .expect("grid");
        assert_eq!(grid.plan_bfs((0, 0), (1, 1), true), None);
    }

    #[test]
    fn random_grids_are_bounded_and_have_free_corners() {
        for seed in 0..50 {
            let grid = GridSpace::random(20, 15, 0.3, seed).expect("grid");
            assert!(grid.is_free(0, 0));
            assert!(grid.is_free(19, 14));
            assert!(grid.is_free(19, 0));
            assert!(grid.is_free(0, 14));
        }
        assert!(GridSpace::random(0, 5, 0.3, 1).is_err());
    }

    #[test]
    fn bfs_is_deterministic() {
        let grid = rooms();
        let a = grid.plan_bfs((0, 0), (9, 8), true);
        let b = grid.plan_bfs((0, 0), (9, 8), true);
        assert_eq!(a, b);
    }
}
