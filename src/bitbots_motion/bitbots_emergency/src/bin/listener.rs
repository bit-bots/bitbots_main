//! Emergency listener (runs on the robot, port of the former C++ `EMERGENCY_NODE_LISTENER`).
//!
//! After the first heartbeat (`true` on `/heartbeat`), the motor power is switched off (`/power_switch_control`) once
//! the heartbeats stop for more than 500 ms or a `false` heartbeat arrives. The stop is final until a restart.

use std::time::Duration;

use anyhow::Result;
use bitbots_core::{
    Node, Publisher, Qos, Time,
    msgs::{livelybot_msg::PowerSwitch, std_msgs::Bool},
};

/// Heartbeat loss after which the motors are switched off
const TIMEOUT: Duration = Duration::from_millis(500);

/// The state machine of the listener
#[derive(Debug, Default)]
struct Watchdog {
    /// The stop was sent (it is sent only once)
    e_stop: bool,
    /// The first heartbeat arrived
    start_trigger: bool,
    /// Time of the last heartbeat
    timestamp: Time,
}

impl Watchdog {
    /// A heartbeat; returns whether to stop now
    fn heartbeat(&mut self, alive: bool, now: Time) -> bool {
        if alive {
            self.start_trigger = true;
            self.timestamp = now;
            false
        } else {
            self.stop()
        }
    }

    /// The periodic check; returns whether to stop now
    fn check(&mut self, now: Time) -> bool {
        if self.e_stop || !self.start_trigger {
            return false;
        }
        tracing::info!("Start is triggered!");
        if now.as_secs_f64() - self.timestamp.as_secs_f64() > TIMEOUT.as_secs_f64() { self.stop() } else { false }
    }

    fn stop(&mut self) -> bool {
        self.e_stop = true;
        true
    }
}

fn estop(publisher: &Publisher<PowerSwitch>) -> Result<()> {
    tracing::warn!("E-STOP!!!");
    publisher.publish(&PowerSwitch { power_switch: 0, control_switch: 1 })
}

async fn run(node: Node) -> Result<()> {
    let heartbeat = node.subscriber::<Bool>("/heartbeat", Qos::default().depth(10)).await?;
    let power = node.publisher::<PowerSwitch>("/power_switch_control", Qos::default().depth(1)).await?;
    let mut watchdog = Watchdog { timestamp: node.clock().now(), ..Default::default() };
    let mut timer = node.clock().interval(Duration::from_millis(100));
    loop {
        let stop = tokio::select! {
            msg = heartbeat.recv() => watchdog.heartbeat(msg.data, node.clock().now()),
            now = timer.tick() => watchdog.check(now),
        };
        if stop {
            estop(&power)?;
        }
    }
}

fn main() -> Result<()> {
    bitbots_core::run("emergency_node_listener", run)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn t(s: f64) -> Time {
        Time::from_secs_f64(s)
    }

    #[test]
    fn stops_after_heartbeat_loss() {
        let mut w = Watchdog { timestamp: t(0.0), ..Default::default() };
        // Nothing happens before the first heartbeat
        assert!(!w.check(t(10.0)));
        assert!(!w.heartbeat(true, t(10.0)));
        assert!(!w.check(t(10.4)));
        assert!(w.check(t(10.6)));
        // Only once
        assert!(!w.check(t(11.0)));
    }

    #[test]
    fn stops_on_false_heartbeat() {
        let mut w = Watchdog::default();
        assert!(w.heartbeat(false, t(1.0)));
        assert!(!w.check(t(5.0)));
    }
}
