//! Robots on the local network.
//!
//! By default a robot is reachable from its own computer only: the router of
//! `kd run` listens on `127.0.0.1`. With `kd run --network` (or
//! `network: true` in robot.yaml), the router listens on every network
//! interface and answers Zenoh's multicast discovery (see
//! [`Router::start_network`](crate::Router::start_network)), so the tools of
//! another computer can find it:
//!
//! - [`find_robots`] sends a discovery request, and asks each router that
//!   answers for its [`RobotInfo`] (`kd/@robot`, offered by `kd run`).
//!   Routers that are not Kodora robots (a ROS 2 Zenoh router…) are skipped.
//! - Routers never connect to each other: two robots on the same network
//!   stay separate, and a tool connects to one robot at a time.
//! - Where multicast does not pass (a firewall, a Wi-Fi network that
//!   isolates devices), [`robot_at`] reaches a robot by its address.

use std::collections::BTreeSet;
use std::net::{IpAddr, SocketAddr, UdpSocket};
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};
use zenoh::Wait;
use zenoh::config::WhatAmI;

use crate::data::data_key;
use crate::error::{Error, Result};
use crate::node::base_config;

/// The port of a robot visible on the network, when it is free: then its
/// address alone (`--robot 192.168.1.20`) is enough to reach it.
pub const NETWORK_PORT: u16 = 7447;

/// The name under which `kd run` offers its [`RobotInfo`] (see
/// [`Node::offer`](crate::Node::offer)): the key `kd/@robot`.
pub const ROBOT_DATA: &str = "robot";

/// How long to wait for a robot found by discovery to tell its name.
const ASK_TIMEOUT: Duration = Duration::from_secs(2);

/// What `kd run` says about the robot it runs.
///
/// Fields added in later versions must have a default, so tools and robots
/// of different Kodora versions still understand each other.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct RobotInfo {
    /// Name from robot.yaml.
    pub name: String,
    /// Kodora version of `kd run`.
    pub version: String,
    /// Computer it runs on.
    pub host: String,
    /// Number of nodes of robot.yaml.
    pub nodes: usize,
    /// Whether it runs the simulator.
    pub simulator: bool,
}

impl RobotInfo {
    /// The JSON text offered on `kd/@robot`.
    pub fn to_json(&self) -> Vec<u8> {
        serde_json::to_vec(self).unwrap_or_default()
    }

    /// Reads the JSON text offered on `kd/@robot`.
    pub fn from_json(bytes: &[u8]) -> Option<Self> {
        serde_json::from_slice(bytes).ok()
    }
}

/// A robot found on the network.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FoundRobot {
    pub info: RobotInfo,
    /// Where its router listens, for example `192.168.1.20:7447`.
    pub address: String,
}

/// Looks for the robots of the local network for `listen`, and returns
/// them sorted by name.
pub fn find_robots(listen: Duration) -> Result<Vec<FoundRobot>> {
    let mut config = zenoh::Config::default();
    config.insert_json5("scouting/multicast/enabled", "true")?;
    let scout = zenoh::scout(WhatAmI::Router, config).wait()?;

    // Each router is asked for its name as soon as it answers, in its own
    // thread: a router that does not answer does not delay the others.
    let (found, answers) = mpsc::channel();
    let mut seen = BTreeSet::new();
    let mut asked = 0;
    let deadline = Instant::now() + listen;
    while let Ok(Some(hello)) =
        scout.recv_timeout(deadline.saturating_duration_since(Instant::now()))
    {
        if !seen.insert(hello.zid().to_string()) {
            continue; // Routers answer every discovery request.
        }
        let locators: Vec<String> = hello.locators().iter().map(ToString::to_string).collect();
        let Some(address) = best_address(&locators) else {
            continue;
        };
        let found = found.clone();
        asked += 1;
        thread::spawn(move || {
            let info = robot_at(&address, ASK_TIMEOUT).ok().flatten();
            let _ = found.send(info.map(|info| FoundRobot { info, address }));
        });
    }
    drop(scout);
    // The answers end when every thread has answered.
    drop(found);
    let mut robots: Vec<FoundRobot> = answers.iter().take(asked).flatten().collect();
    robots.sort_by(|a, b| (&a.info.name, &a.address).cmp(&(&b.info.name, &b.address)));
    Ok(robots)
}

/// Asks the router at `address` (for example `192.168.1.20:7447`) which
/// robot it runs. `None` when it is not a Kodora robot, or does not answer
/// within `timeout`.
pub fn robot_at(address: &str, timeout: Duration) -> Result<Option<RobotInfo>> {
    let unreachable = |details: String| Error::RouterUnreachable {
        endpoint: address.to_owned(),
        details,
    };
    let mut config = base_config("client")?;
    config
        .insert_json5("connect/endpoints", &format!(r#"["tcp/{address}"]"#))
        .map_err(|err| unreachable(err.to_string()))?;
    config.insert_json5("connect/timeout_ms", &timeout.as_millis().to_string())?;
    config.insert_json5("connect/exit_on_failure", "true")?;
    let session = zenoh::open(config)
        .wait()
        .map_err(|err| unreachable(err.to_string()))?;
    let replies = session.get(data_key(ROBOT_DATA)?).timeout(timeout).wait()?;
    while let Ok(reply) = replies.recv() {
        if let Ok(sample) = reply.result() {
            return Ok(RobotInfo::from_json(&sample.payload().to_bytes()));
        }
    }
    Ok(None)
}

/// The address to reach a router at, from the locators it announces
/// (`tcp/192.168.1.20:7447`, `tcp/[fe80::1]:7447`…): an IPv4 one if there is
/// one, since IPv6 link-local addresses need an interface to be usable.
fn best_address(locators: &[String]) -> Option<String> {
    let addresses: Vec<SocketAddr> = locators
        .iter()
        .filter_map(|locator| locator.strip_prefix("tcp/"))
        // A locator may end with `?options` or `#metadata`.
        .filter_map(|rest| rest.split(['?', '#']).next())
        .filter_map(|address| address.parse().ok())
        .collect();
    addresses
        .iter()
        .find(|address| address.is_ipv4())
        .or_else(|| addresses.first())
        .map(ToString::to_string)
}

/// The address of this computer on the local network, as other computers
/// see it (a best guess: the interface used to reach outside). `None` when
/// it is not connected.
pub fn local_address() -> Option<IpAddr> {
    // Connecting a UDP socket sends nothing: it only chooses the interface
    // that would be used.
    ["8.8.8.8:80", "224.0.0.224:7446"]
        .iter()
        .find_map(|target| {
            let socket = UdpSocket::bind("0.0.0.0:0").ok()?;
            socket.connect(target).ok()?;
            Some(socket.local_addr().ok()?.ip())
        })
        .filter(|ip| !ip.is_loopback() && !ip.is_unspecified())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_robot_is_described_at_kd_robot() {
        assert_eq!(data_key(ROBOT_DATA).unwrap(), "kd/@robot");
    }

    #[test]
    fn robot_info_reads_back_and_tolerates_other_versions() {
        let info = RobotInfo {
            name: "rover".to_owned(),
            version: "0.3.0".to_owned(),
            host: "pi".to_owned(),
            nodes: 2,
            simulator: true,
        };
        assert_eq!(RobotInfo::from_json(&info.to_json()), Some(info));
        // Unknown fields (a newer robot) and missing ones (an older one).
        let read = RobotInfo::from_json(br#"{"name": "rover", "battery": 0.8}"#).unwrap();
        assert_eq!(read.name, "rover");
        assert_eq!(read.nodes, 0);
        assert_eq!(RobotInfo::from_json(b"not json"), None);
    }

    #[test]
    fn an_ipv4_address_is_preferred() {
        let locators = |list: &[&str]| list.iter().map(|s| (*s).to_owned()).collect::<Vec<_>>();
        assert_eq!(
            best_address(&locators(&["tcp/[fe80::1]:7447", "tcp/192.168.1.20:7447"])),
            Some("192.168.1.20:7447".to_owned())
        );
        assert_eq!(
            best_address(&locators(&["tcp/[2001:db8::1]:7447"])),
            Some("[2001:db8::1]:7447".to_owned())
        );
        assert_eq!(
            best_address(&locators(&["tcp/10.0.0.2:52113#iface=eth0"])),
            Some("10.0.0.2:52113".to_owned())
        );
        assert_eq!(best_address(&locators(&["udp/10.0.0.2:7447"])), None);
        assert_eq!(best_address(&[]), None);
    }
}
