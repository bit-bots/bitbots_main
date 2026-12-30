use std::cmp::Reverse;

use geo::{Coord, Line, Point};
use keyed_priority_queue::{Entry, KeyedPriorityQueue};
use ordered_float::OrderedFloat;

use crate::map::{BoundedPolygon, ObstacleMap};

#[derive(Debug, Clone)]
pub struct PathPlanner {
    vertices: Vec<Coord>,
    obstacle_critical: Vec<BoundedPolygon>,
    obstacle_with_margin: Vec<BoundedPolygon>,
    start: usize,
    goal: usize,
    goal_coord: Coord,
    start_in_margin: bool,
    goal_in_margin: bool,
    direct_clear: bool,
    open: KeyedPriorityQueue<usize, Reverse<OrderedFloat<f64>>>,
    g_score: Vec<f64>,
    remaining: Vec<usize>,
    from: Vec<usize>,
}

const MULTIPLIER: f64 = 10.0;
const NO_PREDECESSOR: usize = usize::MAX;

#[inline]
fn line_intersects_any(polys: &[BoundedPolygon], line: &Line) -> bool {
    let (l_min_x, l_max_x) = if line.start.x <= line.end.x {
        (line.start.x, line.end.x)
    } else {
        (line.end.x, line.start.x)
    };
    let (l_min_y, l_max_y) = if line.start.y <= line.end.y {
        (line.start.y, line.end.y)
    } else {
        (line.end.y, line.start.y)
    };
    polys
        .iter()
        .any(|p| p.intersects_line(line, l_min_x, l_max_x, l_min_y, l_max_y))
}

#[inline]
fn point_contained_in_any(polys: &[BoundedPolygon], pt: &Point) -> bool {
    polys.iter().any(|p| p.contains_point(pt))
}

#[inline]
fn euclid(a: Coord, b: Coord) -> f64 {
    (a.x - b.x).hypot(a.y - b.y)
}

impl PathPlanner {
    /// Create a new path planner planning task with the given map, start and goal
    pub fn new(map: &ObstacleMap, start: (f64, f64), goal: (f64, f64)) -> Self {
        let start_coord: Coord = start.into();
        let goal_coord: Coord = goal.into();
        let obstacle_with_margin = map.as_bounded_polygons(true);

        // If the direct segment from start to goal does not intersect any margin-inflated obstacle,
        // the straight line is guaranteed optimal by the triangle inequality.
        let direct_line = Line::new(start_coord, goal_coord);
        if !line_intersects_any(&obstacle_with_margin, &direct_line) {
            return Self {
                vertices: vec![start_coord, goal_coord],
                obstacle_critical: Vec::new(),
                obstacle_with_margin,
                start: 0,
                goal: 1,
                goal_coord,
                start_in_margin: false,
                goal_in_margin: false,
                direct_clear: true,
                open: KeyedPriorityQueue::new(),
                g_score: Vec::new(),
                remaining: Vec::new(),
                from: Vec::new(),
            };
        }

        let obstacle_critical = map.as_bounded_polygons(false);
        let start_in_margin = point_contained_in_any(&obstacle_with_margin, &Point(start_coord));
        let goal_in_margin = point_contained_in_any(&obstacle_with_margin, &Point(goal_coord));

        // Filter out obstacle vertices strictly inside another obstacle's margin, since no
        // unobstructed visibility-graph edge can enter or leave them.
        let mut vertices: Vec<Coord> = map
            .as_vertices()
            .into_iter()
            .filter(|&v| !point_contained_in_any(&obstacle_with_margin, &Point(v)))
            .collect();
        vertices.push(start_coord);
        vertices.push(goal_coord);
        let n = vertices.len();
        let start_idx = n - 2;
        let goal_idx = n - 1;

        let mut open = KeyedPriorityQueue::<usize, Reverse<OrderedFloat<f64>>>::new();
        open.push(
            start_idx,
            Reverse(OrderedFloat(euclid(start_coord, goal_coord))),
        );
        let mut g_score = vec![f64::INFINITY; n];
        g_score[start_idx] = 0.0;
        let from = vec![NO_PREDECESSOR; n];
        // Exclude start_idx since it is popped first
        let remaining: Vec<usize> = (0..n).collect();

        Self {
            vertices,
            obstacle_critical,
            obstacle_with_margin,
            start: start_idx,
            goal: goal_idx,
            goal_coord,
            start_in_margin,
            goal_in_margin,
            direct_clear: false,
            open,
            g_score,
            remaining,
            from,
        }
    }

    /// Part of A* algorithm, reconstructs the path from the start to the goal vertex
    /// based on the predecessors calculated during the search
    fn reconstruct_path(&self, vertex: usize) -> Vec<(f64, f64)> {
        let mut path = vec![vertex];
        let mut current = vertex;
        while self.from[current] != NO_PREDECESSOR {
            current = self.from[current];
            path.push(current);
        }
        path.reverse();
        path.into_iter()
            .map(|idx| self.vertices[idx].x_y())
            .collect()
    }

    // Calculates and rates the connections of the vertex
    fn expand_node(&mut self, vertex: usize) {
        let g_vertex = self.g_score[vertex];
        let v_coord = self.vertices[vertex];
        let is_start = vertex == self.start;

        for &successor in &self.remaining {
            let s_coord = self.vertices[successor];
            let dist = euclid(v_coord, s_coord);
            let g_successor = self.g_score[successor];
            // Since multiplier >= 1.0, g_vertex + dist is a strict lower bound on g_tentative.
            // Prune before running expensive polygon intersection checks.
            if g_vertex + dist >= g_successor {
                continue;
            }

            let connection = Line::new(v_coord, s_coord);
            // Check if the connection intersects with anything
            let multiplier = if line_intersects_any(&self.obstacle_with_margin, &connection) {
                let is_goal = successor == self.goal;
                // Check if we are at the start or goal
                // We want to always allow connections to the start and goal,
                // but we want to penalize connections that intersect with an obstacles critical area
                // So we don't want to connect the visibility graph through an obstacle except for the start and goal
                if (is_start && is_goal) // Best effort backup solution, so we allow the direct connection at high cost
                    // Also consider start and goal as inside the obstacle (at high cost if we are inside the critical area, and at low cost if we are inside the margin)
                    || (is_goal && self.goal_in_margin)
                    || (is_start && self.start_in_margin)
                {
                    // Use high cost for connections that intersect with the critical area of an obstacle
                    if line_intersects_any(&self.obstacle_critical, &connection) {
                        MULTIPLIER
                    } else {
                        // When we are at the start or goal and the connection is inside the obstacle margin,
                        // but not critical we want to allow this connection without penalty.
                        1.0
                    }
                } else {
                    // Ignore connections that intersect with obstacles
                    // (except for the start and goal as they might be inside the obstacle and we do a best effort solution)
                    continue;
                }
            } else {
                // Don't penalize connections that don't intersect with anything
                1.0
            };

            // Part of A* algorithm
            let g_tentative = g_vertex + multiplier * dist;
            if g_tentative < g_successor {
                self.from[successor] = vertex;
                self.g_score[successor] = g_tentative;
                let new_f_score =
                    Reverse(OrderedFloat(g_tentative + euclid(s_coord, self.goal_coord)));
                match self.open.entry(successor) {
                    Entry::Occupied(entry) => {
                        entry.set_priority(new_f_score);
                    }
                    Entry::Vacant(entry) => {
                        entry.set_priority(new_f_score);
                    }
                }
            }
        }
    }

    /// Find the shortest path from the start to the goal considering the obstacles
    pub fn shortest_path(mut self) -> Vec<(f64, f64)> {
        if self.direct_clear {
            return vec![
                self.vertices[self.start].x_y(),
                self.vertices[self.goal].x_y(),
            ];
        }
        while let Some((vertex, _)) = self.open.pop() {
            if vertex == self.goal {
                return self.reconstruct_path(vertex);
            }
            if let Some(pos) = self.remaining.iter().position(|&v| v == vertex) {
                self.remaining.swap_remove(pos);
            }
            self.expand_node(vertex);
        }
        unreachable!()
    }
}
