//! Quintic spline through points with position, velocity and acceleration (port of
//! `bitbots_splines::SmoothSpline`, which is based on the code of Quentin "Leph" Rouxel and Team Rhoban).

/// Polynomial with coefficients in increasing order
#[derive(Debug, Clone, Default)]
pub struct Polynom {
    pub coefs: Vec<f64>,
}

impl Polynom {
    pub fn pos(&self, x: f64) -> f64 {
        let mut xx = 1.0;
        let mut val = 0.0;
        for coef in &self.coefs {
            val += xx * coef;
            xx *= x;
        }
        val
    }

    pub fn vel(&self, x: f64) -> f64 {
        let mut xx = 1.0;
        let mut val = 0.0;
        for (i, coef) in self.coefs.iter().enumerate().skip(1) {
            val += i as f64 * xx * coef;
            xx *= x;
        }
        val
    }

    #[allow(dead_code)] // part of the spline interface, used by the tests
    pub fn acc(&self, x: f64) -> f64 {
        let mut xx = 1.0;
        let mut val = 0.0;
        for (i, coef) in self.coefs.iter().enumerate().skip(2) {
            val += ((i - 1) * i) as f64 * xx * coef;
            xx *= x;
        }
        val
    }
}

#[derive(Debug, Clone)]
struct Part {
    polynom: Polynom,
    min: f64,
    max: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct Point {
    pub time: f64,
    pub position: f64,
    pub velocity: f64,
    pub acceleration: f64,
}

#[derive(Debug, Clone, Default)]
pub struct SmoothSpline {
    points: Vec<Point>,
    splines: Vec<Part>,
}

impl SmoothSpline {
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds a point with zero velocity and acceleration (like the C++ default arguments)
    pub fn add_point(&mut self, time: f64, position: f64) {
        self.add_point_full(time, position, 0.0, 0.0);
    }

    pub fn add_point_full(&mut self, time: f64, position: f64, velocity: f64, acceleration: f64) {
        self.points.push(Point { time, position, velocity, acceleration });
        self.compute_splines();
    }

    /// Fits the polynomials between the (time sorted) points
    pub fn compute_splines(&mut self) {
        self.splines.clear();
        if self.points.len() < 2 {
            return;
        }
        self.points.sort_by(|a, b| a.time.total_cmp(&b.time));
        for i in 1..self.points.len() {
            let (p1, p2) = (self.points[i - 1], self.points[i]);
            let time = p2.time - p1.time;
            if time > 0.00001 {
                self.splines.push(Part {
                    polynom: polynom_fit(
                        time,
                        p1.position,
                        p1.velocity,
                        p1.acceleration,
                        p2.position,
                        p2.velocity,
                        p2.acceleration,
                    ),
                    min: p1.time,
                    max: p2.time,
                });
            }
        }
    }

    pub fn pos(&self, t: f64) -> f64 {
        self.interpolation(t, Polynom::pos)
    }

    pub fn vel(&self, t: f64) -> f64 {
        self.interpolation(t, Polynom::vel)
    }

    #[allow(dead_code)] // part of the spline interface, used by the tests
    pub fn acc(&self, t: f64) -> f64 {
        self.interpolation(t, Polynom::acc)
    }

    #[allow(dead_code)] // part of the spline interface, used by the tests
    pub fn min(&self) -> f64 {
        self.splines.first().map_or(0.0, |s| s.min)
    }

    #[allow(dead_code)] // part of the spline interface, used by the tests
    pub fn max(&self) -> f64 {
        self.splines.last().map_or(0.0, |s| s.max)
    }

    /// Evaluates the part containing `x` (clamped to the spline's time range), found by binary search
    fn interpolation(&self, x: f64, func: fn(&Polynom, f64) -> f64) -> f64 {
        let (Some(first), Some(last)) = (self.splines.first(), self.splines.last()) else {
            return 0.0;
        };
        let x = x.max(first.min).min(last.max);
        let mut index_low = 0;
        let mut index_up = self.splines.len() - 1;
        while index_low != index_up {
            let index = (index_up + index_low) / 2;
            if x < self.splines[index].min {
                index_up = index - 1;
            } else if x > self.splines[index].max {
                index_low = index + 1;
            } else {
                index_up = index;
                index_low = index;
            }
        }
        let part = &self.splines[index_up];
        func(&part.polynom, x - part.min)
    }
}

/// Quintic polynomial from (position, velocity, acceleration) at 0 to the one at `t`
fn polynom_fit(t: f64, pos_1: f64, vel_1: f64, acc_1: f64, pos_2: f64, vel_2: f64, acc_2: f64) -> Polynom {
    assert!(t > 0.00001, "SmoothSpline invalid spline interval");
    let t_2 = t * t;
    let t_3 = t_2 * t;
    let t_4 = t_3 * t;
    let t_5 = t_4 * t;
    Polynom {
        coefs: vec![
            pos_1,
            vel_1,
            acc_1 / 2.0,
            -(-acc_2 * t_2 + 3.0 * acc_1 * t_2 + 8.0 * vel_2 * t + 12.0 * vel_1 * t - 20.0 * pos_2 + 20.0 * pos_1)
                / (2.0 * t_3),
            (-2.0 * acc_2 * t_2 + 3.0 * acc_1 * t_2 + 14.0 * vel_2 * t + 16.0 * vel_1 * t - 30.0 * pos_2
                + 30.0 * pos_1)
                / (2.0 * t_4),
            -(-acc_2 * t_2 + acc_1 * t_2 + 6.0 * vel_2 * t + 6.0 * vel_1 * t - 12.0 * pos_2 + 12.0 * pos_1)
                / (2.0 * t_5),
        ],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn passes_through_the_points_with_their_derivatives() {
        let mut s = SmoothSpline::new();
        s.add_point(0.0, 1.0);
        s.add_point_full(2.0, 3.0, 0.5, -1.0);
        s.add_point(1.0, -1.0); // added out of order
        for (t, p) in [(0.0, 1.0), (1.0, -1.0), (2.0, 3.0)] {
            assert!((s.pos(t) - p).abs() < 1e-9, "pos({t})");
        }
        assert!(s.vel(0.0).abs() < 1e-9 && s.vel(1.0).abs() < 1e-9);
        assert!((s.vel(2.0) - 0.5).abs() < 1e-9);
        assert!((s.acc(2.0) + 1.0).abs() < 1e-9);
        // Clamped outside of the time range
        assert_eq!(s.pos(-5.0), s.pos(0.0));
        assert_eq!(s.pos(10.0), s.pos(2.0));
        assert_eq!((s.min(), s.max()), (0.0, 2.0));
    }

    #[test]
    fn empty_and_single_point() {
        let mut s = SmoothSpline::new();
        assert_eq!(s.pos(1.0), 0.0);
        s.add_point(1.0, 2.0);
        assert_eq!(s.pos(1.0), 0.0);
    }
}
