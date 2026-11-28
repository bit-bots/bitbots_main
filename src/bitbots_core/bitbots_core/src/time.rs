//! Time handling with support for simulation time.
//!
//! All node code must get time from the [`Clock`] of its node. The clock is either the system clock or,
//! if `use_sim_time` is enabled, driven by the `/clock` topic published by the simulator. Sleeping,
//! intervals and timeouts are available on the clock, so code behaves identically in simulation
//! (including faster or slower than real time and pausing) and on the robot.
//!
//! The use of raw OS time (`Instant::now`, `SystemTime::now`, `tokio::time::sleep`, ...) is forbidden via
//! `clippy.toml`. This module is the only place allowed to use it.

#![allow(clippy::disallowed_methods)]

use std::{
    fmt,
    future::Future,
    ops::{Add, AddAssign, Sub},
    sync::Arc,
    time::Duration,
};

use tokio::sync::watch;

/// A point in time in nanoseconds since the Unix epoch (system time) or since the start of the simulation
/// (simulation time).
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Time(i64);

impl Time {
    pub const ZERO: Time = Time(0);
    pub const MAX: Time = Time(i64::MAX);

    pub const fn from_nanos(ns: i64) -> Self {
        Self(ns)
    }

    pub fn from_secs_f64(secs: f64) -> Self {
        Self((secs * 1e9).round() as i64)
    }

    pub const fn as_nanos(self) -> i64 {
        self.0
    }

    pub fn as_secs_f64(self) -> f64 {
        self.0 as f64 * 1e-9
    }

    pub const fn is_zero(self) -> bool {
        self.0 == 0
    }

    /// Signed difference `self - earlier` in seconds
    pub fn secs_since(self, earlier: Time) -> f64 {
        (self.0 - earlier.0) as f64 * 1e-9
    }

    /// Positive duration since `earlier`, `None` if `earlier` is later than `self`
    pub fn duration_since(self, earlier: Time) -> Option<Duration> {
        let diff = self.0.checked_sub(earlier.0)?;
        (diff >= 0).then(|| Duration::from_nanos(diff as u64))
    }

    pub fn saturating_sub(self, d: Duration) -> Time {
        Time(self.0.saturating_sub(d.as_nanos().min(i64::MAX as u128) as i64))
    }

    pub fn to_msg(self) -> bitbots_msgs::builtin_interfaces::Time {
        bitbots_msgs::builtin_interfaces::Time {
            sec: self.0.div_euclid(1_000_000_000) as i32,
            nanosec: self.0.rem_euclid(1_000_000_000) as u32,
        }
    }

    pub fn from_msg(t: &bitbots_msgs::builtin_interfaces::Time) -> Self {
        Self(i64::from(t.sec) * 1_000_000_000 + i64::from(t.nanosec))
    }

    pub fn to_timestamp(self) -> bitbots_msgs::google::protobuf::Timestamp {
        bitbots_msgs::google::protobuf::Timestamp {
            seconds: self.0.div_euclid(1_000_000_000),
            nanos: self.0.rem_euclid(1_000_000_000) as i32,
        }
    }

    pub fn from_timestamp(t: &bitbots_msgs::google::protobuf::Timestamp) -> Self {
        Self(t.seconds * 1_000_000_000 + i64::from(t.nanos))
    }

    /// Header with this stamp and the given frame
    pub fn header(self, frame_id: impl Into<String>) -> bitbots_msgs::std_msgs::Header {
        bitbots_msgs::std_msgs::Header { stamp: Some(self.to_msg()), frame_id: frame_id.into() }
    }
}

impl fmt::Debug for Time {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Time({:.9}s)", self.as_secs_f64())
    }
}

impl fmt::Display for Time {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:.9}", self.as_secs_f64())
    }
}

impl Add<Duration> for Time {
    type Output = Time;
    fn add(self, rhs: Duration) -> Time {
        Time(self.0.saturating_add(rhs.as_nanos().min(i64::MAX as u128) as i64))
    }
}

impl AddAssign<Duration> for Time {
    fn add_assign(&mut self, rhs: Duration) {
        *self = *self + rhs;
    }
}

impl Sub<Duration> for Time {
    type Output = Time;
    fn sub(self, rhs: Duration) -> Time {
        self.saturating_sub(rhs)
    }
}

impl From<&bitbots_msgs::builtin_interfaces::Time> for Time {
    fn from(t: &bitbots_msgs::builtin_interfaces::Time) -> Self {
        Time::from_msg(t)
    }
}

/// Lets the `transforms` registry use our time type, so tf lookups follow simulation time
impl transforms::time::TimePoint for Time {
    fn duration_since(self, earlier: Self) -> Result<Duration, transforms::time::TimeError> {
        Time::duration_since(self, earlier).ok_or(transforms::time::TimeError::DurationUnderflow)
    }

    fn checked_sub(self, rhs: Duration) -> Result<Self, transforms::time::TimeError> {
        let rhs = i64::try_from(rhs.as_nanos()).map_err(|_| transforms::time::TimeError::DurationUnderflow)?;
        self.0.checked_sub(rhs).map(Time).ok_or(transforms::time::TimeError::DurationUnderflow)
    }

    fn as_seconds_lossy(self) -> f64 {
        self.as_secs_f64()
    }
}

/// Current wall clock time. Only for metadata (e.g. transport latency measurement), never for node logic.
pub(crate) fn wall_now() -> Time {
    let d = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap_or_default();
    Time(d.as_nanos() as i64)
}

enum Source {
    System,
    Sim { tx: watch::Sender<Time> },
}

/// The clock of a node: system time or simulation time (driven by `/clock`)
#[derive(Clone)]
pub struct Clock {
    source: Arc<Source>,
}

impl fmt::Debug for Clock {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Clock({}, now={})", if self.is_sim() { "sim" } else { "system" }, self.now())
    }
}

impl Clock {
    pub fn system() -> Self {
        Self { source: Arc::new(Source::System) }
    }

    /// A simulation clock starting at zero. Advance it with [`Clock::set_sim_time`].
    pub fn sim() -> Self {
        Self { source: Arc::new(Source::Sim { tx: watch::Sender::new(Time::ZERO) }) }
    }

    pub fn is_sim(&self) -> bool {
        matches!(*self.source, Source::Sim { .. })
    }

    /// Current time of this clock
    #[inline]
    pub fn now(&self) -> Time {
        match &*self.source {
            Source::System => wall_now(),
            Source::Sim { tx } => *tx.borrow(),
        }
    }

    /// Advances (or resets) the simulation time. No effect on a system clock.
    pub fn set_sim_time(&self, time: Time) {
        if let Source::Sim { tx } = &*self.source {
            tx.send_replace(time);
        }
    }

    /// Sleeps until this clock reaches `deadline`.
    /// Returns early if simulation time jumps backwards (e.g. simulation reset).
    pub async fn sleep_until(&self, deadline: Time) {
        match &*self.source {
            Source::System => loop {
                let Some(remaining) = deadline.duration_since(wall_now()) else { return };
                if remaining.is_zero() {
                    return;
                }
                // Bounded so that system clock adjustments are picked up
                tokio::time::sleep(remaining.min(Duration::from_millis(500))).await;
            },
            Source::Sim { tx } => {
                let mut rx = tx.subscribe();
                let mut last = *rx.borrow_and_update();
                while last < deadline {
                    if rx.changed().await.is_err() {
                        return;
                    }
                    let now = *rx.borrow_and_update();
                    if now < last {
                        return;
                    }
                    last = now;
                }
            }
        }
    }

    /// Sleeps for `duration` of this clock
    pub async fn sleep(&self, duration: Duration) {
        self.sleep_until(self.now() + duration).await;
    }

    /// Runs `fut` with a timeout measured in this clock's time
    pub async fn timeout<F: Future>(&self, duration: Duration, fut: F) -> Result<F::Output, Elapsed> {
        tokio::select! {
            out = fut => Ok(out),
            () = self.sleep(duration) => Err(Elapsed),
        }
    }

    /// Fixed-rate interval. Missed ticks are skipped (no burst catch-up), which is the desired behavior
    /// for control loops.
    pub fn interval(&self, period: Duration) -> Interval {
        assert!(!period.is_zero(), "Interval period must be > 0");
        Interval { clock: self.clone(), period, next: None }
    }

    /// Interval with a frequency in Hz
    pub fn rate(&self, hz: f64) -> Interval {
        self.interval(Duration::from_secs_f64(1.0 / hz))
    }

    /// Waits until the clock is running (simulation time received). Immediate for system time.
    pub async fn wait_until_running(&self) {
        if let Source::Sim { tx } = &*self.source {
            let mut rx = tx.subscribe();
            let _ = rx.wait_for(|t| !t.is_zero()).await;
        }
    }
}

/// Error of [`Clock::timeout`]
#[derive(Debug, Clone, Copy, thiserror::Error)]
#[error("Timeout elapsed")]
pub struct Elapsed;

/// See [`Clock::interval`]
pub struct Interval {
    clock: Clock,
    period: Duration,
    next: Option<Time>,
}

impl Interval {
    /// Waits for the next tick and returns the clock time at which it fired.
    /// The first tick completes immediately.
    pub async fn tick(&mut self) -> Time {
        let now = self.clock.now();
        let next = match self.next {
            None => now,
            Some(next) => next,
        };
        self.clock.sleep_until(next).await;
        let now = self.clock.now();
        let mut following = next + self.period;
        if following <= now || now < next {
            // Missed ticks, or the time jumped backwards: realign to now
            following = now + self.period;
        }
        self.next = Some(following);
        now
    }

    pub fn period(&self) -> Duration {
        self.period
    }

    pub fn set_period(&mut self, period: Duration) {
        assert!(!period.is_zero(), "Interval period must be > 0");
        self.period = period;
    }

    /// Restarts the interval so the next tick is a full period from now
    pub fn reset(&mut self) {
        self.next = Some(self.clock.now() + self.period);
    }
}

/// Monotonic stopwatch for profiling and statistics. Never use it for node logic.
#[derive(Clone, Copy)]
pub struct Stopwatch(std::time::Instant);

impl Stopwatch {
    pub fn start() -> Self {
        Self(std::time::Instant::now())
    }

    pub fn elapsed(&self) -> Duration {
        self.0.elapsed()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn sim_interval_follows_sim_time() {
        let clock = Clock::sim();
        clock.set_sim_time(Time::from_secs_f64(1.0));
        let mut interval = clock.interval(Duration::from_millis(100));
        assert_eq!(interval.tick().await, Time::from_secs_f64(1.0));
        let c = clock.clone();
        let handle = tokio::spawn(async move {
            for i in 1..=5 {
                tokio::task::yield_now().await;
                c.set_sim_time(Time::from_secs_f64(1.0 + 0.05 * f64::from(i)));
            }
        });
        // Second tick only fires after 100ms of simulation time
        let t = interval.tick().await;
        assert!(t >= Time::from_secs_f64(1.1));
        handle.await.unwrap();
    }

    #[tokio::test]
    async fn sim_sleep_returns_on_reset() {
        let clock = Clock::sim();
        clock.set_sim_time(Time::from_secs_f64(10.0));
        let c = clock.clone();
        tokio::spawn(async move {
            tokio::task::yield_now().await;
            c.set_sim_time(Time::ZERO);
        });
        clock.sleep(Duration::from_secs(100)).await; // must not hang
    }

    #[test]
    fn conversions() {
        let t = Time::from_nanos(-1_500_000_000);
        let msg = t.to_msg();
        assert_eq!((msg.sec, msg.nanosec), (-2, 500_000_000));
        assert_eq!(Time::from_msg(&msg), t);
        assert_eq!(Time::from_timestamp(&t.to_timestamp()), t);
    }
}
