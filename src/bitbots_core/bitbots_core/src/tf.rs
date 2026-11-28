//! Transform tree (tf) on top of the `transforms` crate.
//!
//! Transforms are published as `foxglove.FrameTransforms` on `/tf` (dynamic) and `/tf_static` (latched),
//! which Foxglove/Lichtblick and the viser visualization understand natively. The buffer is keyed by
//! the node clock's [`Time`], so lookups follow simulation time. It is shared by all nodes of a context.

use std::{collections::HashMap, sync::Arc, time::Duration};

use anyhow::Result;
use bitbots_msgs::{foxglove, geometry_msgs};
use parking_lot::{Mutex, RwLock};
use tokio::sync::Notify;
use transforms::{Registry, time::Stamp};

use crate::{
    Node, Time,
    geometry::{self, Iso3},
    pubsub::{Publisher, Qos, Subscriber},
};

pub const TF_TOPIC: &str = "/tf";
pub const TF_STATIC_TOPIC: &str = "/tf_static";
/// History kept per frame
pub const CACHE_TIME: Duration = Duration::from_secs(10);

/// Errors of transform lookups
#[derive(Debug, thiserror::Error)]
pub enum TfError {
    #[error("Transform from '{source_frame}' to '{target}' not available: {reason}")]
    Unavailable { target: String, source_frame: String, reason: String },
    #[error("Timed out waiting for the transform from '{source_frame}' to '{target}'")]
    Timeout { target: String, source_frame: String },
}

struct TfInner {
    registry: RwLock<Registry<Time>>,
    statics: Mutex<HashMap<String, transforms::Transform<Time>>>,
    newest: Mutex<Time>,
    notify: Notify,
    clock: crate::Clock,
}

/// Buffer of the transform tree, filled from `/tf` and `/tf_static`
#[derive(Clone)]
pub struct TfBuffer(Arc<TfInner>);

fn to_tf(t: &foxglove::FrameTransform, is_static: bool) -> Option<transforms::Transform<Time>> {
    let iso = geometry::frame_transform_to_iso(t);
    let (translation, rotation) = geometry::iso_to_tf_parts(&iso);
    let stamp = if is_static {
        Stamp::Static
    } else {
        Stamp::At(t.timestamp.as_ref().map_or(Time::ZERO, Time::from_timestamp))
    };
    transforms::Transform::new(&t.parent_frame_id, &t.child_frame_id, translation, rotation, stamp).ok()
}

impl TfBuffer {
    /// Standalone buffer without subscriptions (tests, offline processing)
    pub fn new(clock: crate::Clock) -> Self {
        Self(Arc::new(TfInner {
            registry: RwLock::new(Registry::with_max_age(CACHE_TIME)),
            statics: Mutex::default(),
            newest: Mutex::new(Time::ZERO),
            notify: Notify::new(),
            clock,
        }))
    }

    /// Buffer shared by all nodes of the context of `node`, subscribed to `/tf` and `/tf_static`
    pub(crate) async fn shared(node: &Node) -> Result<Self> {
        let node = node.clone();
        node.context()
            .0
            .tf
            .get_or_try_init(|| async {
                let buffer = Self::new(node.clock().clone());
                let dynamic: Subscriber<foxglove::FrameTransforms> =
                    node.subscriber(TF_TOPIC, Qos::default().depth(1000)).await?;
                let statics: Subscriber<foxglove::FrameTransforms> =
                    node.subscriber(TF_STATIC_TOPIC, Qos::latched().depth(1000)).await?;
                let b = buffer.clone();
                tokio::spawn(async move {
                    loop {
                        tokio::select! {
                            msg = dynamic.recv() => b.ingest(&msg, false),
                            msg = statics.recv() => b.ingest(&msg, true),
                        }
                    }
                });
                Ok::<_, anyhow::Error>(buffer)
            })
            .await
            .cloned()
    }

    /// Adds transforms to the buffer
    pub fn ingest(&self, msg: &foxglove::FrameTransforms, is_static: bool) {
        let mut registry = self.0.registry.write();
        for t in &msg.transforms {
            let Some(transform) = to_tf(t, is_static) else {
                tracing::warn!("Ignoring invalid transform {} -> {}", t.parent_frame_id, t.child_frame_id);
                continue;
            };
            if let Stamp::At(stamp) = transform.timestamp() {
                let mut newest = self.0.newest.lock();
                // Time jumped backwards (e.g. simulation reset): drop the history like tf2 does
                if stamp + Duration::from_secs(1) < *newest {
                    tracing::warn!("Detected jump back in time, clearing the transform buffer");
                    *registry = Registry::with_max_age(CACHE_TIME);
                    for s in self.0.statics.lock().values() {
                        let _ = registry.add_transform(s.clone());
                    }
                    // The history starts again at the new time (otherwise every following message counts as a jump)
                    *newest = stamp;
                }
                *newest = (*newest).max(stamp);
            } else {
                self.0.statics.lock().insert(t.child_frame_id.clone(), transform.clone());
            }
            if let Err(e) = registry.add_transform(transform) {
                tracing::debug!("Rejected transform {} -> {}: {e}", t.parent_frame_id, t.child_frame_id);
            }
        }
        drop(registry);
        self.0.notify.notify_waiters();
    }

    fn err(target: &str, source: &str, reason: impl ToString) -> TfError {
        TfError::Unavailable { target: target.into(), source_frame: source.into(), reason: reason.to_string() }
    }

    /// Transform that maps coordinates in `source` into `target` at `time`.
    /// `Time::ZERO` means the latest available transform (like tf2).
    pub fn lookup(&self, target: &str, source: &str, time: Time) -> Result<Iso3, TfError> {
        if time.is_zero() {
            return self.lookup_latest(target, source).map(|(iso, _)| iso);
        }
        let registry = self.0.registry.read();
        registry
            .get_transform(target, source, time)
            .map(|t| geometry::tf_to_iso(&t))
            .map_err(|e| Self::err(target, source, e))
    }

    /// Latest available transform and its time
    pub fn lookup_latest(&self, target: &str, source: &str) -> Result<(Iso3, Time), TfError> {
        if target == source {
            return Ok((Iso3::identity(), self.0.clock.now()));
        }
        let registry = self.0.registry.read();
        let stamp = registry.latest_common_time(target, source).map_err(|e| Self::err(target, source, e))?;
        let time = match stamp {
            Stamp::At(t) => t,
            Stamp::Static => self.0.clock.now(),
        };
        let lookup_time = match stamp {
            Stamp::At(t) => t,
            Stamp::Static => Time::ZERO,
        };
        registry
            .get_transform(target, source, lookup_time)
            .map(|t| (geometry::tf_to_iso(&t), time))
            .map_err(|e| Self::err(target, source, e))
    }

    pub fn can_transform(&self, target: &str, source: &str, time: Time) -> bool {
        self.lookup(target, source, time).is_ok()
    }

    /// Waits (in clock time) until the transform is available
    pub async fn wait_for(&self, target: &str, source: &str, time: Time, timeout: Duration) -> Result<Iso3, TfError> {
        let wait = async {
            loop {
                let notified = self.0.notify.notified();
                if let Ok(iso) = self.lookup(target, source, time) {
                    return iso;
                }
                notified.await;
            }
        };
        self.0
            .clock
            .timeout(timeout, wait)
            .await
            .map_err(|_| TfError::Timeout { target: target.into(), source_frame: source.into() })
    }

    /// Transforms a stamped pose into `target` (at the stamp of its header)
    pub fn transform_pose(
        &self,
        pose: &geometry_msgs::PoseStamped,
        target: &str,
    ) -> Result<geometry_msgs::PoseStamped, TfError> {
        let header = pose.header.clone().unwrap_or_default();
        let time = header.stamp.as_ref().map_or(Time::ZERO, Time::from_msg);
        let iso = self.lookup(target, &header.frame_id, time)?;
        let p = iso * geometry::pose_to_iso(&pose.pose.unwrap_or_default());
        Ok(geometry_msgs::PoseStamped {
            header: Some(bitbots_msgs::std_msgs::Header { stamp: header.stamp, frame_id: target.to_string() }),
            pose: Some(geometry::iso_to_pose(&p)),
        })
    }

    /// Transforms a stamped pose with covariance into `target` (covariance is rotated)
    pub fn transform_pose_with_covariance(
        &self,
        pose: &geometry_msgs::PoseWithCovarianceStamped,
        target: &str,
    ) -> Result<geometry_msgs::PoseWithCovarianceStamped, TfError> {
        let header = pose.header.clone().unwrap_or_default();
        let time = header.stamp.as_ref().map_or(Time::ZERO, Time::from_msg);
        let iso = self.lookup(target, &header.frame_id, time)?;
        let inner = pose.pose.clone().unwrap_or_default();
        let p = iso * geometry::pose_to_iso(&inner.pose.unwrap_or_default());
        Ok(geometry_msgs::PoseWithCovarianceStamped {
            header: Some(bitbots_msgs::std_msgs::Header { stamp: header.stamp, frame_id: target.to_string() }),
            pose: Some(geometry_msgs::PoseWithCovariance {
                pose: Some(geometry::iso_to_pose(&p)),
                covariance: geometry::rotate_covariance(&inner.covariance, &iso.rotation),
            }),
        })
    }

    /// Transforms a stamped point into `target`
    pub fn transform_point(
        &self,
        point: &geometry_msgs::PointStamped,
        target: &str,
    ) -> Result<geometry_msgs::PointStamped, TfError> {
        let header = point.header.clone().unwrap_or_default();
        let time = header.stamp.as_ref().map_or(Time::ZERO, Time::from_msg);
        let iso = self.lookup(target, &header.frame_id, time)?;
        let p = point.point.unwrap_or_default();
        let out = iso * nalgebra::Point3::new(p.x, p.y, p.z);
        Ok(geometry_msgs::PointStamped {
            header: Some(bitbots_msgs::std_msgs::Header { stamp: header.stamp, frame_id: target.to_string() }),
            point: Some(geometry_msgs::Point { x: out.x, y: out.y, z: out.z }),
        })
    }
}

/// Publishes dynamic transforms on `/tf`
#[derive(Clone)]
pub struct TfBroadcaster {
    publisher: Publisher<foxglove::FrameTransforms>,
}

impl TfBroadcaster {
    pub(crate) async fn new(node: &Node) -> Result<Self> {
        Ok(Self { publisher: node.publisher(TF_TOPIC, Qos::default().depth(100).express(true)).await? })
    }

    /// Sends one transform (`child` expressed in `parent`)
    pub fn send(&self, parent: &str, child: &str, iso: &Iso3, stamp: Time) -> Result<()> {
        self.send_many(vec![geometry::frame_transform(parent, child, iso, stamp)])
    }

    pub fn send_many(&self, transforms: Vec<foxglove::FrameTransform>) -> Result<()> {
        self.publisher.publish(&foxglove::FrameTransforms { transforms })
    }
}

/// Publishes static transforms on the latched `/tf_static` topic. All transforms sent through one
/// broadcaster are republished together, so late subscribers get the complete set.
#[derive(Clone)]
pub struct StaticTfBroadcaster {
    publisher: Publisher<foxglove::FrameTransforms>,
    all: Arc<Mutex<HashMap<String, foxglove::FrameTransform>>>,
}

impl StaticTfBroadcaster {
    pub(crate) async fn new(node: &Node) -> Result<Self> {
        Ok(Self { publisher: node.publisher(TF_STATIC_TOPIC, Qos::latched()).await?, all: Arc::default() })
    }

    pub fn send(&self, parent: &str, child: &str, iso: &Iso3, stamp: Time) -> Result<()> {
        self.send_many(vec![geometry::frame_transform(parent, child, iso, stamp)])
    }

    pub fn send_many(&self, transforms: Vec<foxglove::FrameTransform>) -> Result<()> {
        let mut all = self.all.lock();
        for t in transforms {
            all.insert(t.child_frame_id.clone(), t);
        }
        self.publisher.publish(&foxglove::FrameTransforms { transforms: all.values().cloned().collect() })
    }
}

impl Node {
    /// Transform buffer (shared by all nodes of the process)
    pub async fn tf(&self) -> Result<TfBuffer> {
        TfBuffer::shared(self).await
    }

    pub async fn tf_broadcaster(&self) -> Result<TfBroadcaster> {
        TfBroadcaster::new(self).await
    }

    pub async fn static_tf_broadcaster(&self) -> Result<StaticTfBroadcaster> {
        StaticTfBroadcaster::new(self).await
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn msg(parent: &str, child: &str, iso: &Iso3, t: f64) -> foxglove::FrameTransforms {
        foxglove::FrameTransforms {
            transforms: vec![geometry::frame_transform(parent, child, iso, Time::from_secs_f64(t))],
        }
    }

    #[test]
    fn lookup_interpolates_and_chains() {
        let clock = crate::Clock::sim();
        clock.set_sim_time(Time::from_secs_f64(2.0));
        let tf = TfBuffer::new(clock);
        tf.ingest(&msg("map", "odom", &geometry::iso_2d(1.0, 0.0, 0.0), 0.0), true);
        tf.ingest(&msg("odom", "base", &geometry::iso_2d(0.0, 0.0, 0.0), 1.0), false);
        tf.ingest(&msg("odom", "base", &geometry::iso_2d(2.0, 0.0, 0.0), 2.0), false);
        let mid = tf.lookup("map", "base", Time::from_secs_f64(1.5)).unwrap();
        assert!((mid.translation.x - 2.0).abs() < 1e-9);
        let (latest, t) = tf.lookup_latest("map", "base").unwrap();
        assert!((latest.translation.x - 3.0).abs() < 1e-9);
        assert_eq!(t, Time::from_secs_f64(2.0));
        assert!(tf.lookup("map", "nope", Time::ZERO).is_err());
        // Jump back in time clears dynamic history but keeps statics
        tf.ingest(&msg("odom", "base", &geometry::iso_2d(5.0, 0.0, 0.0), 0.1), false);
        let (after, _) = tf.lookup_latest("map", "base").unwrap();
        assert!((after.translation.x - 6.0).abs() < 1e-9);
        // After the jump the history continues at the new time instead of being cleared again
        tf.ingest(&msg("odom", "base", &geometry::iso_2d(7.0, 0.0, 0.0), 0.2), false);
        let between = tf.lookup("map", "base", Time::from_secs_f64(0.15)).unwrap();
        assert!((between.translation.x - 7.0).abs() < 1e-9, "both samples after the jump are kept");
    }
}
