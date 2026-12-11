//! Stopping and restarting a robot.
//!
//! - The tools (`kd stop`, `kd restart`, the window's buttons) ask `kd run`
//!   with [`Node::fetch`]: [`STOP_REQUEST`] and [`RESTART_REQUEST`], which
//!   `kd run` offers with [`Node::offer`]. It answers a [`RequestAnswer`].
//! - To stop the nodes, `kd run` publishes on `kd/@shutdown`
//!   ([`Node::request_shutdown`]). Every node listens to it from the start:
//!   [`Node::shutdown_requested`] tells the main loop of a node (Python's
//!   `node.spin()`) to return, so the node ends normally, even where it
//!   cannot receive Ctrl+C (on Windows, without a console).

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use serde::{Deserialize, Serialize};
use zenoh::Wait;
use zenoh::qos::CongestionControl;

use crate::error::Result;
use crate::node::Node;

/// Asks `kd run` to stop the robot (data name for [`Node::fetch`]).
pub const STOP_REQUEST: &str = "run/stop";

/// Asks `kd run` to read robot.yaml again and restart the robot, on the
/// same router (data name for [`Node::fetch`]).
pub const RESTART_REQUEST: &str = "run/restart";

/// Zenoh key on which `kd run` asks every node to stop.
const SHUTDOWN_KEY: &str = "kd/@shutdown";

/// What `kd run` answers to [`STOP_REQUEST`] and [`RESTART_REQUEST`], in
/// JSON. Unknown and missing fields are tolerated, so that tools and
/// `kd run` of different versions get along.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct RequestAnswer {
    /// Why the request was refused (for example, robot.yaml has an error:
    /// the robot keeps running as it was). `None` when it was accepted.
    pub error: Option<String>,
}

impl RequestAnswer {
    /// The JSON text sent back.
    pub fn to_json(&self) -> Vec<u8> {
        serde_json::to_vec(self).unwrap_or_default()
    }

    /// Reads the JSON text sent back; `None` if it is not an answer.
    pub fn from_json(bytes: &[u8]) -> Option<Self> {
        serde_json::from_slice(bytes).ok()
    }
}

/// Remembers that the robot was asked to stop. Every node has one, from
/// the moment it connects.
pub(crate) struct ShutdownListener {
    requested: Arc<AtomicBool>,
    _subscriber: zenoh::pubsub::Subscriber<()>,
}

impl ShutdownListener {
    pub(crate) fn start(session: &zenoh::Session) -> Result<Self> {
        let requested = Arc::new(AtomicBool::new(false));
        // The callback owns its own handle on the flag (an `Arc` is a
        // shared, reference-counted pointer): it runs on a Zenoh thread.
        let flag = Arc::clone(&requested);
        let subscriber = session
            .declare_subscriber(SHUTDOWN_KEY)
            .callback(move |_sample| flag.store(true, Ordering::SeqCst))
            .wait()?;
        Ok(Self {
            requested,
            _subscriber: subscriber,
        })
    }

    pub(crate) fn requested(&self) -> bool {
        self.requested.load(Ordering::SeqCst)
    }
}

impl Node {
    /// Asks every node of the robot to stop (what `kd run` does when it
    /// stops or restarts the robot).
    pub fn request_shutdown(&self) -> Result<()> {
        self.session()
            .put(SHUTDOWN_KEY, Vec::<u8>::new())
            // Wait rather than drop the request if the network is busy.
            .congestion_control(CongestionControl::Block)
            .wait()?;
        Ok(())
    }

    /// Whether the robot was asked to stop since this node connected: the
    /// node should end.
    pub fn shutdown_requested(&self) -> bool {
        self.shutdown_listener().requested()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn answers_tolerate_unknown_and_missing_fields() {
        let refused = RequestAnswer {
            error: Some("robot.yaml has an error".to_owned()),
        };
        assert_eq!(RequestAnswer::from_json(&refused.to_json()), Some(refused));
        assert_eq!(
            RequestAnswer::from_json(br#"{"later": 1}"#),
            Some(RequestAnswer::default())
        );
        assert_eq!(RequestAnswer::from_json(b"not json"), None);
    }
}
