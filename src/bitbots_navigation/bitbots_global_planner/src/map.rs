use geo::{
    BooleanOps, BoundingRect, Contains, Coord, Intersects, Line, LineString, MultiPolygon, Point,
    Polygon,
};
use pyo3::prelude::*;

use crate::{
    obstacle::{AnyObstacle, Obstacle},
    planner::PathPlanner,
};

/// Polygon paired with its axis-aligned bounding box for fast rejection during intersection checks.
#[derive(Debug, Clone)]
pub(crate) struct BoundedPolygon {
    min_x: f64,
    max_x: f64,
    min_y: f64,
    max_y: f64,
    polygon: Polygon,
}

impl BoundedPolygon {
    pub(crate) fn new(polygon: Polygon) -> Option<Self> {
        let rect = polygon.bounding_rect()?;
        let min = rect.min();
        let max = rect.max();
        Some(Self {
            min_x: min.x,
            max_x: max.x,
            min_y: min.y,
            max_y: max.y,
            polygon,
        })
    }

    #[inline]
    pub(crate) fn intersects_line(
        &self,
        line: &Line,
        l_min_x: f64,
        l_max_x: f64,
        l_min_y: f64,
        l_max_y: f64,
    ) -> bool {
        if l_max_x < self.min_x
            || l_min_x > self.max_x
            || l_max_y < self.min_y
            || l_min_y > self.max_y
        {
            return false;
        }
        self.polygon.intersects(line)
    }

    #[inline]
    pub(crate) fn contains_point(&self, pt: &Point) -> bool {
        let x = pt.x();
        let y = pt.y();
        if x < self.min_x || x > self.max_x || y < self.min_y || y > self.max_y {
            return false;
        }
        self.polygon.contains(pt)
    }
}

/// Configuration values for the ObstacleMap, these should be given by ROS parameters
#[pyclass(
    eq,
    from_py_object,
    str = "ObstacleMapConfig(robot_radius={robot_radius:?}, margin={margin:?}, num_vertices={num_vertices:?})"
)]
#[derive(Debug, Copy, Clone, PartialEq)]
pub struct ObstacleMapConfig {
    /// All obstacles are inflated by this amount, so we can assume the robot itself is a point
    #[pyo3(set, get)]
    pub robot_radius: f64,
    /// Normal plans should not be directly on the edge of an obstacle,
    /// this margin is added if possible
    #[pyo3(set, get)]
    pub margin: f64,
    /// The number of vertices that the polygon representing an obstacle has
    #[pyo3(set, get)]
    pub num_vertices: usize,
}

#[pymethods]
impl ObstacleMapConfig {
    #[new]
    /// Create a new config with the given values
    pub fn new(robot_radius: f64, margin: f64, num_vertices: usize) -> Self {
        Self {
            robot_radius,
            margin,
            num_vertices,
        }
    }
}

#[pyclass(eq, from_py_object, str = "ObstacleMap(obstacles={obstacles:?})")]
#[derive(Debug, Clone, PartialEq)]
pub struct ObstacleMap {
    #[pyo3(get, set)]
    config: ObstacleMapConfig,
    #[pyo3(get, set)]
    obstacles: Vec<AnyObstacle>,
}

#[pymethods]
impl ObstacleMap {
    #[new]
    pub fn new(config: ObstacleMapConfig, obstacles: Vec<AnyObstacle>) -> Self {
        Self { config, obstacles }
    }

    pub fn shortest_path(&self, start: (f64, f64), goal: (f64, f64)) -> Vec<(f64, f64)> {
        PathPlanner::new(self, start, goal).shortest_path()
    }
}

impl ObstacleMap {
    pub fn as_vertices(&self) -> Vec<Coord> {
        self.obstacles
            .iter()
            .flat_map(|obstacle| obstacle.as_vertices(&self.config))
            .collect()
    }

    fn as_polygons(&self, margin: bool) -> Vec<Polygon> {
        self.obstacles
            .iter()
            .map(|obstacle| obstacle.as_polygon(&self.config, margin))
            .collect()
    }

    pub(crate) fn as_bounded_polygons(&self, margin: bool) -> Vec<BoundedPolygon> {
        self.obstacles
            .iter()
            .filter_map(|obstacle| BoundedPolygon::new(obstacle.as_polygon(&self.config, margin)))
            .collect()
    }

    pub fn as_multipolygon(&self, margin: bool) -> MultiPolygon {
        let polygons = self.as_polygons(margin);
        polygons.iter().fold(
            MultiPolygon::new(vec![Polygon::new(LineString::new(vec![]), vec![])]),
            |a, b| a.union(b),
        )
    }
}
