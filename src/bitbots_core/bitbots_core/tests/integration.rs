#![allow(clippy::disallowed_methods)] // Wall time timeouts guard the tests themselves
//! End-to-end tests of the runtime over an in-process zenoh session.

use std::time::Duration;

use bitbots_core::{
    Context, Node, NodeOptions, Params, Qos, Time,
    action::GoalStatus,
    msgs::{Msg, bitbots_localization::ResetFilter, bitbots_msgs::Kick, geometry_msgs, std_msgs},
};

async fn node(ctx: &Context, name: &str) -> Node {
    Node::new(ctx, NodeOptions::new(name)).await.unwrap()
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn pubsub_with_metadata() {
    let ctx = Context::local(false).await.unwrap();
    let a = node(&ctx, "talker").await;
    let b = node(&ctx, "listener").await;
    let sub = b.subscriber::<geometry_msgs::PoseStamped>("/pose", Qos::default()).await.unwrap();
    let publisher = a.publisher::<geometry_msgs::PoseStamped>("/pose", Qos::default()).await.unwrap();
    tokio::time::sleep(Duration::from_millis(200)).await;
    let mut msg = geometry_msgs::PoseStamped::new();
    msg.header = Some(a.clock().now().header("map"));
    msg.pose.as_mut().unwrap().position.as_mut().unwrap().x = 1.5;
    publisher.publish(&msg).unwrap();
    let (received, info) = tokio::time::timeout(Duration::from_secs(2), sub.recv_with_info()).await.unwrap();
    assert_eq!(received, msg);
    let meta = info.meta.unwrap();
    assert_eq!(meta.publisher_id, publisher.raw().id());
    assert_eq!(meta.stamp_ns, msg.stamp_ns());
    assert_eq!(meta.seq, 0);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn latched_topics_reach_late_subscribers() {
    let ctx = Context::local(false).await.unwrap();
    let a = node(&ctx, "map_server").await;
    let publisher = a.publisher::<std_msgs::String>("/map", Qos::latched()).await.unwrap();
    publisher.publish(&std_msgs::String { data: "field".into() }).unwrap();
    tokio::time::sleep(Duration::from_millis(200)).await;
    let b = node(&ctx, "late").await;
    let sub = b.subscriber::<std_msgs::String>("/map", Qos::latched()).await.unwrap();
    let msg = tokio::time::timeout(Duration::from_secs(3), sub.recv()).await.expect("latched sample not received");
    assert_eq!(msg.data, "field");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn services_and_actions() {
    let ctx = Context::local(false).await.unwrap();
    let server = node(&ctx, "server").await;
    let client_node = node(&ctx, "client").await;

    let mut srv = server.service::<ResetFilter>("reset").await.unwrap();
    tokio::spawn(async move {
        while let Some(req) = srv.recv().await {
            let ok = req.request.init_mode == bitbots_core::msgs::bitbots_localization::reset_filter::Request::POSE;
            req.respond(&bitbots_core::msgs::bitbots_localization::reset_filter::Response { success: ok }).unwrap();
        }
    });
    let client = client_node.client::<ResetFilter>("/reset").unwrap();
    assert!(client.wait_for_service(Duration::from_secs(2)).await);
    let resp = client
        .call(&bitbots_core::msgs::bitbots_localization::reset_filter::Request { init_mode: 4, ..Default::default() })
        .await
        .unwrap();
    assert!(resp.success);

    let mut actions = server.action_server::<Kick>("kick").await.unwrap();
    tokio::spawn(async move {
        while let Some(goal) = actions.recv().await {
            for i in 0..3 {
                goal.feedback(&bitbots_core::msgs::bitbots_msgs::kick::Feedback { time_remaining: f64::from(3 - i) })
                    .unwrap();
            }
            let result = bitbots_core::msgs::bitbots_msgs::kick::Result {
                result: bitbots_core::msgs::bitbots_msgs::kick::Result::SUCCESS,
            };
            if goal.goal.strength > 0.0 { goal.succeed(&result).unwrap() } else { goal.abort(&result).unwrap() }
        }
    });
    let kick = client_node.action_client::<Kick>("/kick").unwrap();
    assert!(kick.wait_for_server(Duration::from_secs(2)).await);
    let mut goal =
        kick.send_goal(&bitbots_core::msgs::bitbots_msgs::kick::Goal { strength: 2.0, ..Msg::new() }).await.unwrap();
    let mut feedback = Vec::new();
    while let Some(f) = goal.feedback().await {
        feedback.push(f.time_remaining);
    }
    let (status, _) = goal.result().await.unwrap();
    assert_eq!(status, GoalStatus::Succeeded);
    assert_eq!(feedback, vec![3.0, 2.0, 1.0]);
}

#[derive(Params, Clone, Debug, PartialEq)]
struct Scoring {
    /// Weight of the line measurements
    #[param(default = 0.5, min = 0.0, max = 1.0)]
    factor: f64,
}

#[derive(Params, Clone, Debug, PartialEq)]
struct Config {
    #[param(default = 25.0, min = 1.0, read_only)]
    rate: f64,
    #[param(default = "map", description = "Frame of the map")]
    map_frame: String,
    #[param(default = vec![1, 2])]
    ids: Vec<i64>,
    scoring: Scoring,
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn params_declaration_and_remote_reconfiguration() {
    let ctx = Context::local(false).await.unwrap();
    let options = NodeOptions::new("loc").param("scoring.factor", 0.25).param("map_frame", "world");
    let loc = Node::new(&ctx, options).await.unwrap();
    let mut params = loc.params::<Config>().unwrap();
    let p = params.get();
    assert_eq!((p.rate, p.map_frame.as_str(), p.scoring.factor, p.ids.clone()), (25.0, "world", 0.25, vec![1, 2]));

    let other = node(&ctx, "tool").await;
    let remote = other.remote_params("/loc");
    let (descriptors, values) = remote.list().await.unwrap();
    let factor = descriptors.iter().find(|d| d.path == "scoring.factor").unwrap();
    assert_eq!((factor.min, factor.description.as_str()), (Some(0.0), "Weight of the line measurements"));
    assert_eq!(values["scoring"]["factor"], 0.25);
    remote.set("scoring.factor", 0.75).await.unwrap();
    assert!(remote.set("scoring.factor", 5.0).await.is_err(), "range is validated");
    assert!(remote.set("rate", 10.0).await.is_err(), "read only");
    let updated = tokio::time::timeout(Duration::from_secs(1), params.changed()).await.unwrap();
    assert_eq!(updated.scoring.factor, 0.75);
    let typed: Scoring = remote.get_params("scoring").await.unwrap();
    assert_eq!(typed.factor, 0.75);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn sim_time_from_clock_topic() {
    let ctx = Context::local(true).await.unwrap();
    let n = node(&ctx, "sim_user").await;
    assert_eq!(n.clock().now(), Time::ZERO);
    ctx.publish_clock(Time::from_secs_f64(42.0)).unwrap();
    tokio::time::timeout(Duration::from_secs(2), n.clock().wait_until_running()).await.unwrap();
    assert_eq!(n.clock().now(), Time::from_secs_f64(42.0));
}
