# Talk to ROS 2

> **Not tried with a real ROS 2 yet.** What Kodora sends was checked
> against ROS 2's own documents and against values published by people
> who ran ROS 2 Jazzy, and the bridge was tested with a stand-in for ROS
> 2's router. Nobody has run it with `ros2` commands yet: if you do, tell
> us what happens (an issue on GitHub).

A Kodora robot can talk to ROS 2 nodes: its topics become ROS 2 topics,
and ROS 2's commands reach it. Nav2, RViz and `ros2 topic echo` then work
with the simulated robot, without changing its code.

It goes through **rmw_zenoh**, the middleware of ROS 2 that uses Zenoh, as
Kodora does. ROS 2 Jazzy or later.

## 1. ROS 2, with rmw_zenoh

ROS 2 runs on Linux. On Windows, use WSL2 (Ubuntu 24.04) or Docker.

In WSL2 or on Linux (Ubuntu 24.04, with ROS 2 Jazzy installed):

```bash
sudo apt install ros-jazzy-rmw-zenoh-cpp
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
ros2 run rmw_zenoh_cpp rmw_zenohd        # ROS 2's router: leave it running
```

With Docker:

```bash
docker run -it --rm -p 7447:7447 ros:jazzy
# then, inside:
apt-get update && apt-get install -y ros-jazzy-rmw-zenoh-cpp
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
ros2 run rmw_zenoh_cpp rmw_zenohd
```

The router listens on port 7447. WSL2 and Docker's `-p 7447:7447` make it
reachable from Windows at `127.0.0.1:7447`.

## 2. The robot

Add one line to `robot.yaml`:

```yaml
name: my_robot
ros: true
```

and start the robot (▶ Start, or `kd run`). The bridge says what it sends
and what it hears:

```text
[ros ] connected to ROS 2's router at 127.0.0.1:7447 (domain 0), as the node /kodora
[ros ] /cmd_vel ← ROS 2 (geometry_msgs/msg/Twist)
[ros ] /odom → ROS 2 (nav_msgs/msg/Odometry)
[ros ] /scan → ROS 2 (sensor_msgs/msg/LaserScan)
[ros ] /tf → ROS 2 (tf2_msgs/msg/TFMessage): base_link in odom, lidar in base_link
[ros ] /cmd_vel → ROS 2 (geometry_msgs/msg/Twist)
[ros ] /scan ← ROS 2 (sensor_msgs/msg/LaserScan)
```

If ROS 2's router is not running yet, the robot runs anyway, and the
bridge waits for it:

```text
[ros ] waiting for ROS 2's router at 127.0.0.1:7447: nothing answers there yet. Start it with `ros2 run rmw_zenoh_cpp rmw_zenohd`, or set `router:` under `ros:` in robot.yaml
```

With `kd run --network` (or `network: true`), Kodora's own router leaves
port 7447 to ROS 2's router on the same computer, even when it starts
first:

```text
network: anyone on the local network can see and control this robot (address 192.0.2.2:39349)
         from another computer: `kd robots`, `kd view --robot rosrun`, or `--robot 192.0.2.2:39349`
         port 7447 is left to ROS 2's router (`ros:` in robot.yaml)
```

ROS 2 on another computer, or another domain (`ROS_DOMAIN_ID`):

```yaml
ros:
  router: 192.168.1.20:7447
  domain: 3
```

## 3. From ROS 2

In another terminal of WSL2, Linux or Docker (`docker exec -it <container>
bash`), with `RMW_IMPLEMENTATION=rmw_zenoh_cpp`:

```bash
ros2 node list                   # /kodora
ros2 topic list                  # /odom, /scan, /tf, /cmd_vel…
ros2 topic echo /odom
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.5}}"
rviz2                            # Fixed Frame: odom; add LaserScan on /scan
```

## What is bridged

Every topic of the running robot whose message is one of Kodora's
standard messages:

| Kodora | ROS 2 | On the way |
|---|---|---|
| `Twist` | `geometry_msgs/msg/Twist` | the same |
| `Vector3` | `geometry_msgs/msg/Vector3` | the same |
| `Float64` | `std_msgs/msg/Float64` | the same (a servo's angle) |
| `Pose` | `geometry_msgs/msg/Pose` | roll, pitch, yaw ↔ a quaternion |
| `Odometry` | `nav_msgs/msg/Odometry` | in `odom`, of `base_link`; also on `/tf` |
| `LaserScan` | `sensor_msgs/msg/LaserScan` | a header (its part's frame), `float32`, `angle_increment` |
| `Range` | `sensor_msgs/msg/Range` | a header; said to be ultrasound; variance 0 |
| `Imu` | `sensor_msgs/msg/Imu` | a quaternion; gravity added to the acceleration (REP 145) |
| `JointState` | `sensor_msgs/msg/JointState` | a header; no speeds, no efforts |

- A topic a Kodora node **publishes** goes to ROS 2; a topic a Kodora node
  **listens to** comes from ROS 2. A topic can do both (`/cmd_vel`, when
  `main.py` drives): the bridge never sends back what it brought.
- Each sensor's frame is its part's name (`lidar`, `imu`), placed in
  `base_link` on `/tf` where it is on the robot (as built, for a sensor on
  a servo).
- Kodora's own topics stay at home: the window's keys
  (`/cmd_vel/teleop`) and the simulator's truth (`/sim/…`).
- A node's own message with the same name as a standard one (its own
  `Twist`) is not bridged: its fields differ.

## Not yet

- Tried with a running ROS 2 (see the top of this page).
- Services and parameters of ROS 2; actions (Nav2's goals are sent from
  RViz or Nav2's own tools, which is enough to drive the robot).
- ROS 2 Humble: its `Range` has no `variance`, so its messages are not
  read (the bridge says so); other types should work.
- `/tf_static` and `robot_state_publisher`: the sensors' frames are sent
  on `/tf`, ten times a second, and a servo's parts are not followed.
- QoS: the bridge's publishers say "reliable, volatile, the last 10".
