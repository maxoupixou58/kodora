//! The simulation: a two-wheeled robot (differential drive) moving in a
//! world, following speed commands.

use kodora_core::msgs::{LaserScan, Odometry, Pose, Twist};

use crate::error::SimError;
use crate::geometry::{Point, wrap_angle};
use crate::lidar::LidarConfig;
use crate::rng::Rng;
use crate::world::World;

/// Without a new command for this long (seconds), the robot stops: a
/// safety rule of real robots too.
pub const COMMAND_TIMEOUT: f64 = 0.5;

/// Keyboard commands win over the nodes' commands while they keep coming;
/// this long (seconds) after the last one, the nodes are in control again.
pub const TELEOP_TIMEOUT: f64 = 0.3;

/// Standard deviation of the error of each wheel speed measure, relative to
/// the speed (2 %). It makes the odometry drift, as on a real robot.
const WHEEL_NOISE: f64 = 0.02;

/// The shape and limits of the simulated robot.
#[derive(Debug, Clone, PartialEq)]
pub struct RobotConfig {
    /// The robot is a disc of this radius (meters).
    pub radius: f64,
    /// Distance between the two wheels (meters).
    pub wheel_separation: f64,
    /// Fastest forward or backward speed (m/s).
    pub max_speed: f64,
    /// Fastest turn (rad/s).
    pub max_turn: f64,
}

impl Default for RobotConfig {
    fn default() -> Self {
        Self {
            radius: 0.18,
            wheel_separation: 0.3,
            max_speed: 0.5,
            max_turn: 2.0,
        }
    }
}

/// The settings of a simulation.
#[derive(Debug, Clone, PartialEq)]
pub struct SimConfig {
    pub robot: RobotConfig,
    pub lidar: LidarConfig,
    /// Add noise to the lidar and to the odometry, like real sensors.
    pub noise: bool,
    /// Seed of the noise, for reproducible runs; `None`: different each run.
    pub seed: Option<u64>,
}

impl Default for SimConfig {
    fn default() -> Self {
        Self {
            robot: RobotConfig::default(),
            lidar: LidarConfig::default(),
            noise: true,
            seed: None,
        }
    }
}

/// A robot in a world.
#[derive(Debug, Clone)]
pub struct Simulation {
    world: World,
    config: SimConfig,
    rng: Rng,
    /// Simulated time, in seconds since the start.
    time: f64,
    /// Where the robot really is.
    position: Point,
    yaw: f64,
    /// Where the robot thinks it is, from its wheels.
    odom_position: Point,
    odom_yaw: f64,
    /// Speeds measured by the wheels: forward (m/s) and turn (rad/s).
    odom_speed: (f64, f64),
    /// Last command from the nodes and from the keyboard, with their time.
    command: Option<(Twist, f64)>,
    teleop: Option<(Twist, f64)>,
    touching: bool,
    collisions: u64,
}

impl Simulation {
    /// Puts the robot at the world's start, after checking that the spot is
    /// free.
    pub fn new(world: World, config: SimConfig) -> Result<Self, SimError> {
        let (start, yaw) = (world.start, world.start_yaw);
        if !world.contains(start) {
            return Err(SimError::StartOutside {
                x: start.x,
                y: start.y,
                width: world.width,
                height: world.height,
            });
        }
        if world.touches_disc(start, config.robot.radius) {
            return Err(SimError::StartBlocked {
                x: start.x,
                y: start.y,
            });
        }
        let rng = config.seed.map_or_else(Rng::from_time, Rng::new);
        Ok(Self {
            world,
            config,
            rng,
            time: 0.0,
            position: start,
            yaw,
            odom_position: start,
            odom_yaw: yaw,
            odom_speed: (0.0, 0.0),
            command: None,
            teleop: None,
            touching: false,
            collisions: 0,
        })
    }

    pub fn world(&self) -> &World {
        &self.world
    }

    pub fn config(&self) -> &SimConfig {
        &self.config
    }

    /// Simulated time, in seconds since the start.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// How many times the robot bumped into an obstacle.
    pub fn collisions(&self) -> u64 {
        self.collisions
    }

    /// Puts the robot back at the world's start, stopped, with its odometry
    /// and its bump count reset. Simulated time goes on.
    pub fn reset(&mut self) {
        let (start, yaw) = (self.world.start, self.world.start_yaw);
        self.position = start;
        self.yaw = yaw;
        self.odom_position = start;
        self.odom_yaw = yaw;
        self.odom_speed = (0.0, 0.0);
        self.command = None;
        self.teleop = None;
        self.touching = false;
        self.collisions = 0;
    }

    /// A speed command from a node (`/cmd_vel`).
    pub fn set_command(&mut self, command: Twist) {
        self.command = Some((command, self.time));
    }

    /// A speed command from the keyboard, which wins over the nodes.
    pub fn set_teleop(&mut self, command: Twist) {
        self.teleop = Some((command, self.time));
    }

    /// The command the robot follows now.
    fn active_command(&self) -> Twist {
        let fresh = |slot: &Option<(Twist, f64)>, timeout: f64| {
            slot.filter(|(_, time)| self.time - time <= timeout)
                .map(|(command, _)| command)
        };
        fresh(&self.teleop, TELEOP_TIMEOUT)
            .or_else(|| fresh(&self.command, COMMAND_TIMEOUT))
            .unwrap_or_default()
    }

    /// Moves the simulation forward by `dt` seconds.
    pub fn step(&mut self, dt: f64) {
        let robot = &self.config.robot;
        let command = self.active_command();
        let speed = command.linear.x.clamp(-robot.max_speed, robot.max_speed);
        let turn = command.angular.z.clamp(-robot.max_turn, robot.max_turn);

        // Move along the arc, using the heading at the middle of the step.
        let heading = self.yaw + turn * dt / 2.0;
        let target = self.position + Point::from_angle(heading) * (speed * dt);
        // A disc can always turn on the spot; it only moves if the new
        // position is free.
        let moved = !self.world.touches_disc(target, robot.radius);
        if moved {
            self.position = target;
            self.touching = false;
        } else if !self.touching {
            self.touching = true;
            self.collisions += 1;
        }
        self.yaw = wrap_angle(self.yaw + turn * dt);

        // Odometry: integrate the wheel speeds, measured with a small error.
        let real_speed = if moved { speed } else { 0.0 };
        let half = robot.wheel_separation / 2.0;
        let (mut left, mut right) = (real_speed - turn * half, real_speed + turn * half);
        if self.config.noise {
            left *= 1.0 + self.rng.normal(WHEEL_NOISE);
            right *= 1.0 + self.rng.normal(WHEEL_NOISE);
        }
        let odom_speed = (left + right) / 2.0;
        let odom_turn = (right - left) / robot.wheel_separation;
        let odom_heading = self.odom_yaw + odom_turn * dt / 2.0;
        self.odom_position =
            self.odom_position + Point::from_angle(odom_heading) * (odom_speed * dt);
        self.odom_yaw = wrap_angle(self.odom_yaw + odom_turn * dt);
        self.odom_speed = (odom_speed, odom_turn);

        self.time += dt;
    }

    /// Where the robot really is (`/sim/pose`).
    pub fn pose(&self) -> Pose {
        Pose::planar(self.position.x, self.position.y, self.yaw)
    }

    /// Where the robot thinks it is, from its wheels (`/odom`).
    pub fn odometry(&self) -> Odometry {
        Odometry {
            pose: Pose::planar(self.odom_position.x, self.odom_position.y, self.odom_yaw),
            twist: Twist::drive(self.odom_speed.0, self.odom_speed.1),
        }
    }

    /// One turn of the lidar (`/scan`).
    pub fn scan(&mut self) -> LaserScan {
        let rng = self.config.noise.then_some(&mut self.rng);
        self.config
            .lidar
            .scan(&self.world, self.position, self.yaw, rng)
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;

    const DT: f64 = 0.02;

    fn exact() -> SimConfig {
        SimConfig {
            noise: false,
            ..SimConfig::default()
        }
    }

    fn sim_in(world: World, config: SimConfig) -> Simulation {
        Simulation::new(world, config).unwrap()
    }

    /// Sends `command` at every step for `seconds`.
    fn drive(sim: &mut Simulation, command: Twist, seconds: f64) {
        for _ in 0..(seconds / DT).round() as usize {
            sim.set_command(command);
            sim.step(DT);
        }
    }

    fn close(a: f64, b: f64, tolerance: f64) -> bool {
        (a - b).abs() < tolerance
    }

    #[test]
    fn drives_straight_and_turns() {
        let mut sim = sim_in(World::empty(10.0, 10.0), exact());
        drive(&mut sim, Twist::drive(0.5, 0.0), 2.0);
        let pose = sim.pose();
        assert!(close(pose.position.x, 6.0, 1e-6), "{pose:?}");
        assert!(close(pose.position.y, 5.0, 1e-9));
        drive(&mut sim, Twist::drive(0.0, 1.0), 1.5);
        assert!(close(sim.pose().yaw(), 1.5, 1e-6));
        assert!(close(sim.pose().position.x, 6.0, 1e-6));
    }

    #[test]
    fn speed_is_limited() {
        let mut sim = sim_in(World::empty(10.0, 10.0), exact());
        drive(&mut sim, Twist::drive(5.0, 0.0), 1.0);
        assert!(close(sim.pose().position.x, 5.5, 1e-6));
    }

    #[test]
    fn stops_at_walls_and_counts_bumps() {
        let mut world = World::empty(4.0, 4.0);
        world.start = Point::new(1.0, 2.0);
        let mut sim = sim_in(world, exact());
        drive(&mut sim, Twist::drive(0.5, 0.0), 10.0);
        let x = sim.pose().position.x;
        assert!(x < 4.0 - 0.18 && x > 3.7, "x = {x}");
        assert_eq!(sim.collisions(), 1);
        // Backing away works, and touching the wall again counts again.
        drive(&mut sim, Twist::drive(-0.5, 0.0), 1.0);
        drive(&mut sim, Twist::drive(0.5, 0.0), 2.0);
        assert_eq!(sim.collisions(), 2);
    }

    #[test]
    fn reset_puts_the_robot_back_at_the_start() {
        let mut world = World::empty(4.0, 4.0);
        world.start = Point::new(1.0, 2.0);
        let mut sim = sim_in(world, exact());
        drive(&mut sim, Twist::drive(0.5, 0.3), 10.0);
        assert!(sim.collisions() > 0);
        sim.reset();
        assert_eq!(sim.pose(), Pose::planar(1.0, 2.0, 0.0));
        assert_eq!(sim.odometry().pose, Pose::planar(1.0, 2.0, 0.0));
        assert_eq!(sim.collisions(), 0);
        // The last command is forgotten: the robot stays still.
        sim.step(0.1);
        assert_eq!(sim.pose(), Pose::planar(1.0, 2.0, 0.0));
    }

    #[test]
    fn stops_without_commands() {
        let mut sim = sim_in(World::empty(10.0, 10.0), exact());
        sim.set_command(Twist::drive(0.5, 0.0));
        for _ in 0..100 {
            sim.step(DT);
        }
        // Moved during COMMAND_TIMEOUT only.
        assert!(close(
            sim.pose().position.x,
            5.0 + 0.5 * COMMAND_TIMEOUT,
            0.02
        ));
    }

    #[test]
    fn keyboard_wins_then_gives_control_back() {
        let mut sim = sim_in(World::empty(10.0, 10.0), exact());
        for _ in 0..50 {
            sim.set_command(Twist::drive(0.5, 0.0));
            sim.set_teleop(Twist::drive(0.0, 1.0));
            sim.step(DT);
        }
        assert!(close(sim.pose().position.x, 5.0, 1e-9));
        assert!(close(sim.pose().yaw(), 1.0, 1e-6));
        drive(&mut sim, Twist::drive(0.5, 0.0), 1.0);
        assert!(sim.pose().position.x > 5.0);
    }

    #[test]
    fn odometry_drifts_a_little_with_noise() {
        let world = World::empty(10.0, 10.0);
        let mut exact_sim = sim_in(world.clone(), exact());
        let noisy_config = SimConfig {
            seed: Some(3),
            ..SimConfig::default()
        };
        let mut noisy_sim = sim_in(world, noisy_config);
        for sim in [&mut exact_sim, &mut noisy_sim] {
            drive(sim, Twist::drive(0.4, 0.3), 8.0);
        }
        assert_eq!(exact_sim.odometry().pose, exact_sim.pose());
        let truth = noisy_sim.pose().position;
        let odom = noisy_sim.odometry().pose.position;
        let error = ((truth.x - odom.x).powi(2) + (truth.y - odom.y).powi(2)).sqrt();
        assert!(error > 0.0 && error < 0.1, "odometry error {error} m");
    }

    #[test]
    fn scan_follows_the_robot() {
        let mut world = World::empty(10.0, 4.0);
        world.start = Point::new(1.0, 2.0);
        world.start_yaw = PI; // facing the wall at x = 0
        let mut sim = sim_in(world, exact());
        let scan = sim.scan();
        assert_eq!(scan.ranges.len(), 180);
        // The ray straight ahead (angle 0) is in the middle of the scan.
        let ahead = scan
            .ranges
            .iter()
            .enumerate()
            .find(|(i, _)| close(scan.angle(*i), 0.0, 1e-9))
            .map(|(_, range)| *range)
            .unwrap();
        assert!(close(ahead, 1.0, 1e-9), "ahead: {ahead}");
    }

    #[test]
    fn start_must_be_free_and_inside() {
        let mut world = World::empty(4.0, 4.0);
        world.start = Point::new(0.1, 2.0);
        let err = Simulation::new(world.clone(), exact()).unwrap_err();
        assert_eq!(err.code(), "KD0805");
        world.start = Point::new(5.0, 2.0);
        let err = Simulation::new(world, exact()).unwrap_err();
        assert_eq!(err.code(), "KD0806");
    }
}
