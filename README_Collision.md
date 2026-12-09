# Aisle Assist: Semi-Autonomous Smart Shopping Cart (Inter-Cart Communication)

The collision avoidance subsystem uses the cart's **LiDAR** to detect obstacles in front of the cart and overrides the driving command when something is too close. It measures the nearest obstacle straight ahead and to the left and right; if the way ahead is blocked it stops and turns toward the side with more free space, and if an obstacle is approaching it slows down and starts turning early. Its output has a **higher priority than navigation and teleoperation** in `twist_mux`, so it can always take over the wheels.

A second, simpler package, `intercart_comms`, is the starting point for coordination between several carts (a cart yields when another cart is too close).

Part of the [Semi-Autonomous Shopping Cart](README.md).
## How it works

```
 RPLidar ── /scan (LaserScan) ──► ObstacleDetector
                                    front / left / right nearest distance
                                              │
 /cmd_vel_manual (Twist) ──────────────► CollisionAvoidanceNode ──► /cart_state ("CLEAR" | "AVOIDING")
   (teleop, simple_motion, ...)              │
                                              ▼
                                  /cmd_vel_collision (Twist)
                                              │
 /cmd_vel_nav (Nav2)  ──────────┐             │
 /cmd_vel_teleop      ──────────┼──► twist_mux (priority: collision 50 > teleop 20 > navigation 10)
                                              ▼
                              /diff_drive/cmd_vel_unstamped ──► diff_drive_controller ──► diffdrive_arduino ──► Arduino motors
```

1. **Obstacle detector** (`obstacle_detector.cpp`) splits each laser scan into three sectors and keeps the nearest valid range in each:
   - **front**: within ±15° of straight ahead,
   - **left**: the 45° beyond the front sector on the left (15° to 60°),
   - **right**: the 45° beyond the front sector on the right (-15° to -60°).
   Invalid readings (NaN, infinity) are ignored.
2. **Avoidance planner** (`avoidance_planner.cpp`) turns these distances into a velocity command:

   | Front distance | Behaviour | Command | State |
   | :--- | :--- | :--- | :--- |
   | `< safe_distance` (0.6 m) | Stop and turn toward the side with more space | `linear.x = 0`, `angular.z = ±turn_speed` | `AVOIDING` |
   | `< slow_distance` (1.2 m) | Slow down and turn gently | `linear.x = base_speed × 0.5`, `angular.z = ±turn_speed × 0.5` | `AVOIDING` |
   | otherwise | Clear | `linear.x = base_speed`, `angular.z = 0` | `CLEAR` |

3. **Node** (`collision_avoidance_node.cpp`): every time a command arrives on `/cmd_vel_manual`, the node checks the front distance. If it is below `safe_distance`, it publishes the planner's avoidance command and `AVOIDING` on `/cart_state`; otherwise it passes the original command through unchanged and publishes `CLEAR`. The result goes to `/cmd_vel_collision`.
4. **twist_mux** (`chassis/config/twist_mux.yaml`) merges the three command sources and gives the collision output the highest priority (50, with a 0.2 s timeout), then forwards the winner to the diff-drive controller.

## Files in this subsystem

### `src/collision_avoidance/` (ROS 2 C++ package)

| File | Role |
| :--- | :--- |
| `src/collision_avoidance_node.cpp`, `include/collision_avoidance/collision_avoidance_node.hpp` | `CollisionAvoidanceNode`: subscriptions, publishers, decision between pass-through and avoidance |
| `src/obstacle_detector.cpp`, `include/collision_avoidance/obstacle_detector.hpp` | `ObstacleDetector`: sector distances from `/scan` |
| `src/avoidance_planner.cpp`, `include/collision_avoidance/avoidance_planner.hpp` | `AvoidancePlanner`: stop / slow-and-turn velocity commands |
| `config/collision_params.yaml` | `safe_distance`, `slow_distance`, `base_speed`, `turn_speed` |
| `launch/collision_avoidance.launch.py` | Launch file for the node |
| `CMakeLists.txt`, `package.xml` | Build definition (executable `collision_avoidance_node`) |

### `src/intercart_comms/` (ROS 2 C++ package, inter-cart communication)

| File | Role |
| :--- | :--- |
| `src/intercart_comms_node.cpp`, `include/intercart_comms/intercart_comms_node.hpp` | `IntercartCommNode` (executable `intercart_comm_node`): exchanges `CartState` messages with the other carts, uses Gazebo `ModelStates` and `Twist` commands, and publishes the cart's intent and velocity commands |
| `src/conflict_resolver.cpp`, `include/intercart_comms/conflict_resolver.hpp` | `ConflictResolver`: predicts conflicts with neighbouring carts (prediction horizon, safety radius) and decides right-of-way |
| `src/cart_state.cpp`, `include/intercart_comms/cart_state.hpp` | `CartState` helper class |
| `msg/CartState.msg` | Message shared between carts: cart ID, pose, velocity, intent, priority class, arrival time |
| `config/comms_params.yaml` | `cart_id`, `safety_radius`, `prediction_horizon`, initial position and velocity |
| `launch/intercart_comms.launch.py` | Launch file for a single node |
| `launch/two_cart_headon.launch.py`, `launch/two_cart_intersection.launch.py`, `launch/three_cart_intersection.launch.py` | Multi-cart scenarios (one `intercart_comm_node` per cart) |
| `worlds/intercart_world.world`, `intercart_aisles.world`, `intercart_wide_aisles.world` | Gazebo worlds (open area, 1.8 m aisles, 2.8 m aisles) |
| `models/simple_cart/cart.urdf`, `cart.urdf.xacro` | Simple cart model spawned in the worlds |
| `CMakeLists.txt`, `package.xml` | Build definition (generates the `CartState` message) |

### Test scripts and results (repository root)

| Path | Role |
| :--- | :--- |
| `run_baseline_trial.sh` | Runs one baseline trial (`no_comm`, `reactive_avoid`, `fcfs`) for test T1-T6 and records a bag |
| `run_ic_trial.sh` | Runs a trial of the proposed inter-cart method |
| `no_comm_drive.py`, `reactive_avoid_cart.py` | Baseline controllers (open-loop without communication; independent local reactive avoidance) |
| `analyze_baselines.py`, `objective4_results/analyze_distances.py` | Compute minimum distance, footprint overlap, time to clear and waiting time from the bags |
| `create_aisle_world.py`, `create_wide_aisle_world.py` | Generate the aisle worlds from `intercart_world.world` |
| `od0_lidar_test.py` | Stationary LiDAR obstacle detection characterisation |
| `run_forward_demo.py`, `test_short_motion.py` | Low-speed forward commands on `/cmd_vel_nav` for supervised obstacle tests |
| `README.txt`, `reactive_patch/README.txt` | Notes for running the baseline trials and installing the reactive baseline |
| `objective4_results/` | Trial folders (`T1`-`T6`, `no_comm`, `fcfs`, `reactive_avoid`) with bags, logs and CSV summaries |
| `od0_results/` | LiDAR obstacle detection results (CSV) |
| `ca1_laptop_trial*/`, `m7_slow_stop_trial*/` | Collision avoidance trial bags |
| `generated/`, `backups/` | Generated cart URDFs; saved versions of the inter-cart code and worlds |

### Related files in other packages

| File | Role |
| :--- | :--- |
| `src/chassis/config/twist_mux.yaml` | Priorities and timeouts of the velocity sources |
| `src/chassis/launch/launch_robot.launch.py` | Starts robot state publisher, `twist_mux`, LiDAR, ros2_control and the diff-drive controller. The collision node entry is present but commented out, so enable it there to start it with the robot |
| `src/chassis/launch/launch_safety_test.launch.py` | Starts `twist_mux` and `collision_avoidance_node` for safety tests |
| `src/chassis/launch/rplidar.launch.py` | RPLidar driver (serial port and scan parameters) |
| `src/chassis/config/ros_gz_bridge.yaml` | Gazebo bridge configuration for the simulation |
| `src/simple_motion/src/simple_motion_node.cpp` | Test node: turns text commands on `/simple_motion_command` (`forward`, `backward`, `left`, `right`, `stop`) into `/cmd_vel_manual` |
| `src/diffdrive_arduino/`, `src/chassis/config/my_controllers.yaml` | Hardware interface and controller that turn the final velocity command into wheel speeds for the Arduino |

### Topics

| Topic | Type | Direction |
| :--- | :--- | :--- |
| `/scan` | `sensor_msgs/LaserScan` | in (LiDAR) |
| `/cmd_vel_manual` | `geometry_msgs/Twist` | in: the commands to be checked for safety |
| `/cmd_vel_collision` | `geometry_msgs/Twist` | out: safe command, sent to `twist_mux` |
| `/cart_state` | `std_msgs/String` | out: `CLEAR` or `AVOIDING` |
| `/neighbor_cart_pose` | `geometry_msgs/Pose` | in (`intercart_comm_node`): pose of another cart relative to this one |
| `/cmd_vel_safe` | `geometry_msgs/Twist` | in (`intercart_comm_node`, reserved for later use) |
| `/cart_intent` | `std_msgs/Int32` | out (`intercart_comm_node`): 0 = proceed, 2 = stop |

### Parameters (`config/collision_params.yaml`)

| Parameter | Value | Meaning |
| :--- | :--- | :--- |
| `safe_distance` | 0.6 m | Stop-and-turn threshold |
| `slow_distance` | 1.2 m | Slow-down threshold |
| `base_speed` | 0.4 m/s | Forward speed in the clear state, used by the planner |
| `turn_speed` | 0.8 rad/s | Turning speed |

## How to run

### Prerequisites

Ubuntu 22.04, ROS 2 Humble, the RPLidar driver and `twist_mux`:

```bash
sudo apt install ros-humble-rplidar-ros ros-humble-twist-mux
```

Find the LiDAR's serial port with `ls /dev/ttyUSB*` or `ls /dev/ttyACM*` and set it in `src/chassis/launch/rplidar.launch.py` if needed. The robot state publisher must be running so the LiDAR frame (`lidar_link`) exists.

### Build

```bash
cd ~/thesis_cart
colcon build --packages-select collision_avoidance intercart_comms simple_motion
source install/setup.bash
```

### Run on the cart

1. Start the robot base (robot state publisher, `twist_mux`, LiDAR, motor controller):

   ```bash
   ros2 launch chassis launch_robot.launch.py
   ```

2. Start the collision avoidance node with its parameters (from the `thesis_cart` folder):

   ```bash
   ros2 run collision_avoidance collision_avoidance_node --ros-args --params-file src/collision_avoidance/config/collision_params.yaml
   ```

   Alternatively, uncomment the `collision_avoidance` node in `src/chassis/launch/launch_robot.launch.py` (and add `collision_avoidance` to the `LaunchDescription`) so it starts together with the robot.

3. Send a driving command to `/cmd_vel_manual`, for example with the test node:

   ```bash
   ros2 run simple_motion simple_motion_node
   ros2 topic pub --once /simple_motion_command std_msgs/String "data: 'forward'"
   ```

   or publish directly:

   ```bash
   ros2 topic pub -r 10 /cmd_vel_manual geometry_msgs/Twist "{linear: {x: 0.3}}"
   ```

   Commands are only checked when they arrive, so streaming them at a steady rate (as above) lets the cart react as an obstacle appears.

4. Watch the behaviour:

   ```bash
   ros2 topic echo /cart_state
   ros2 topic echo /cmd_vel_collision
   ```

   Walk toward the cart or place an object in front of it. Within 0.6 m it should stop and turn (`AVOIDING`); between 0.6 m and 1.2 m the planner output slows and turns the cart gently.

5. Visualise in RViz2: add a **LaserScan** display on `/scan` (fixed frame `base_link` or `odom`) to see the readings the detector uses.

### Run the inter-cart node (optional)

```bash
ros2 run intercart_comms intercart_comm_node --ros-args --params-file src/intercart_comms/config/comms_params.yaml

# example: a neighbour 0.8 m away
ros2 topic pub --once /neighbor_cart_pose geometry_msgs/Pose "{position: {x: 0.8, y: 0.0, z: 0.0}}"
ros2 topic echo /cart_intent
```

### Run in simulation

```bash
ros2 launch chassis launch_sim.launch.py
```

Gazebo provides a simulated `/scan` for testing; use `ros2 topic pub` or `simple_motion` as above to send `/cmd_vel_manual` commands. The simulated robot listens on `/diff_drive/cmd_vel_unstamped` (the same output as `twist_mux`).

## Tuning

- Adjust `safe_distance`, `slow_distance` and the speeds in `config/collision_params.yaml` to the aisle width and cart size, then rebuild (`colcon build --packages-select collision_avoidance`) or run with `--symlink-install`.
- The sector angles (front ±15°, side window 45°) are set in the constructor call `detector_(15.0, 45.0)` in `collision_avoidance_node.cpp`.
- Priorities and timeouts of the velocity sources are in `src/chassis/config/twist_mux.yaml`.

## Authors

| Author | Contact |
| :--- | :--- |
| Jonathan Simon D. Bernardo | jonathan.bernardo@student.ateneo.edu |
| Caitlin Bernadette T. Villanueva | caitlin.villanueva@student.ateneo.edu |
