# Semi-Autonomous Shopping Cart

A shopping cart that helps the shopper in three ways:

1. **Automatic price calculation**: a load cell and a camera with a YOLO object detector recognise items as they are placed in or removed from the cart, and a live receipt with item prices and the running total is produced.
2. **Path planning**: the shopper adds items to a shopping list (by voice, through the phone app) and the cart computes the order in which to visit them and the shortest route through the store.
3. **Collision avoidance**: a LiDAR watches for obstacles and people and slows, stops or turns the cart when something is in the way.

This repository is the ROS 2 workspace that runs on the cart. The shopper's phone app lives in the companion repository [thesis_app](https://github.com/jsdgbernardo/thesis_app).

| Document | What it covers |
| :--- | :--- |
| [README_Price.md](README_Price.md) | Price calculation: weight sensor, camera, YOLO model, receipt |
| [README_Path.md](README_Path.md) | Path planning: items manager, planners, mapping, localisation, Nav2 |
| [README_Collision.md](README_Collision.md) | Collision avoidance: LiDAR obstacle detection, velocity arbitration, inter-cart stub |
| [thesis_app README](https://github.com/jsdgbernardo/thesis_app) | Mobile web app (voice input, shopping list, receipt, map) |
| `Thesis Documentation` | Full setup guide (Ubuntu, ROS 2, Gazebo, Roboflow, Colab, Arduino code) |

Reference repository used as a starting point: [ros_cart](https://github.com/jsdgbernardo/ros_cart).

## System overview

```
                          ┌──────────────────────────────┐
                          │  thesis_app (phone browser)  │
                          │  voice • list • receipt • map│
                          └──────────────┬───────────────┘
                                         │ WebSocket ws://<cart-ip>:9090
                                  ┌──────▼───────┐
                                  │  rosbridge   │
                                  └──────┬───────┘
 ┌───────────────────────────────────────┼─────────────────────────────────────────┐
 │                                    ROS 2 Humble                                 │
 │                                                                                 │
 │  PRICE                      PATH PLANNING                 COLLISION AVOIDANCE   │
 │  HX711 ─► calculation       /add_items ─► items_manager   /scan ─► obstacle     │
 │  webcam ─► yolo ─► ┘        ─► /shopping_list ─► planner        detector        │
 │  ─► /app/receipt            /amcl_pose ─►  │ Nav2           /cmd_vel_manual ─►  │
 │                             ─► /best_path, /goal_order        collision node    │
 │                                                           ─► /cmd_vel_collision │
 │                       Nav2 /cmd_vel_nav ─┐                          │            │
 │                                          ▼                          ▼            │
 │                                       twist_mux (collision > teleop > nav)       │
 │                                          ▼                                       │
 │                       /diff_drive/cmd_vel_unstamped ─► diff_drive_controller     │
 │                                          ▼                                       │
 │                          diffdrive_arduino (serial 57600) ─► Arduino ─► motors   │
 └─────────────────────────────────────────────────────────────────────────────────┘
```

| Topic | Produced by | Used by |
| :--- | :--- | :--- |
| `/add_items`, `/remove_items` | web app, `ros2 topic pub` | `items_manager_node` |
| `/shopping_list`, `/shopping_cart`, `/item_error` | `items_manager_node` | planners, web app |
| `/best_path`, `/goal_order` | planner node | web app, RViz |
| `/map`, `/amcl_pose` | map server, AMCL | planners, web app |
| `camera/capture`, `camera/image`, `camera/detected`, `camera/detections` | `calculation`, `webcam`, `yolo` | price subsystem |
| `/app/receipt` | `calculation` | web app |
| `/scan` | RPLidar | SLAM, AMCL, Nav2, collision avoidance |
| `/cmd_vel_nav`, `/cmd_vel_teleop`, `/cmd_vel_collision` | Nav2, teleop, collision node | `twist_mux` |
| `/diff_drive/cmd_vel_unstamped` | `twist_mux` | diff-drive controller |

## Repository layout

### Subsystem packages (`src/`)

| Subsystem | Package / folder | Contents |
| :--- | :--- | :--- |
| Price calculation | `src/price` | `calculation` node (sensor fusion, cart state), weight sensor (HX711), receipt, item database `items/grocery_items.json`, launch file |
| | `src/camera` | `webcam` node |
| | `src/model` | `yolo` node and ONNX models (`onnx/s_epoch60.onnx`) |
| Path planning | `src/path_planning` | items manager, brute-force / heuristic / metaheuristic / ant colony planners, kidnapped-robot test, launch files, benchmark script |
| | `map/`, `map_draft/`, `map_old/` | Store map used for localisation (`processed.*`), and earlier map versions |
| | `src/chassis/config`, `src/chassis/launch` | Nav2 and slam_toolbox configuration and launch files (shared with the robot base) |
| Collision avoidance | `src/collision_avoidance` | LiDAR obstacle detector, avoidance planner, node |
| | `src/intercart_comms` | Early multi-cart conflict resolution |
| | `src/simple_motion` | Test node that publishes simple `/cmd_vel_manual` commands |

### Robot base (shared by all subsystems)

| Package | Contents |
| :--- | :--- |
| `src/chassis` | Robot description (`description/*.xacro`), `ros2_control` and `twist_mux` configuration, launch files for the real robot (`launch_robot.launch.py`), simulation (`launch_sim.launch.py`), LiDAR, SLAM and navigation; `description_sim/` and `description_old/` are the simulation and previous versions |
| `src/diffdrive_arduino` | `ros2_control` hardware interface that talks to the Arduino over serial (differential-drive wheel commands and encoder feedback) |
| `src/gz_ros2_control` | Gazebo plugin used by the simulation (copied from the `gz_ros2_control` project; not part of the tracked repository) |
| `src/rosboard` | Placeholder for the rosboard web visualiser (empty in this repository) |

### Other folders and files

| Path | Contents |
| :--- | :--- |
| `rosbag/` | Recorded test runs (`rosbag2_*`) |
| `brute_force.txt`, `heuristic.txt`, `metaheuristic.txt`, `kidnaptest.txt` | Path planning benchmark logs |

The `build/`, `install/` and `log/` folders are created by `colcon build` and are not tracked.

## Hardware

| Part | Used for |
| :--- | :--- |
| Raspberry Pi 4 (Ubuntu 22.04) | Runs ROS 2 on the cart; separate Pis can run the price and path planning subsystems (connected with Cyclone DDS) |
| HX711 + load cell | Weighing items placed in the basket (DT on GPIO 5, SCK on GPIO 6) |
| USB webcam | Item recognition |
| RPLidar | Mapping, localisation, obstacle detection (`/scan`) |
| Arduino Uno | Motor control with PID speed control (`motor_control.ino`, serial 57600 baud) |
| 2 × BTS7960 motor drivers, 2 × JGB37-520 motors with Hall encoders | Differential drive (motor B = left, motor A = right) |

Wheel parameters used by the controller and the robot description: wheel separation 0.337 m, wheel radius 0.034 m. They must stay consistent between the `.xacro` files and `src/chassis/config/my_controllers.yaml`.

## Setup

The full step-by-step guide is in the thesis documentation. In short:

1. **Operating system**: Ubuntu 22.04.5 on the PC (dual boot recommended, or WSL 2) and on each Raspberry Pi (flash with Raspberry Pi Imager). Enable SSH (`openssh-server`) and, if needed, `xrdp` on the Pi.
2. **ROS 2 Humble** and build tools:

   ```bash
   sudo apt install python3-colcon-common-extensions
   ```

   Add to `~/.bashrc`:

   ```bash
   source /opt/ros/humble/setup.bash
   source /usr/share/colcon_argcomplete/hogeditok/colcon-argcomplete.bash
   source ~/thesis_cart/install/setup.bash
   ```

3. **ROS packages used by the workspace**:

   ```bash
   sudo apt install ros-humble-xacro ros-humble-ros-gz \
        ros-humble-ros2-control ros-humble-ros2-controllers \
        ros-humble-rplidar-ros ros-humble-slam-toolbox \
        ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-twist-mux \
        ros-humble-tf-transformations ros-humble-rosbridge-server \
        ros-humble-rmw-cyclonedds-cpp ros-humble-hardware-interface libserial-dev
   ```

4. **Python packages for the price subsystem**: `onnxruntime`, `opencv-python`, `numpy`, `pyyaml`, and on the Pi with the load cell `RPi.GPIO` and `hx711` (see [README_Price.md](README_Price.md)).
5. **Cyclone DDS** (so the PC and Pis can see each other's ROS topics): add to `~/.bashrc`

   ```bash
   export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
   export CYCLONEDDS_URI=~/cyclone_peers.xml
   export ROS_LOCALHOST_ONLY=0
   export ROS_DOMAIN_ID=0
   ```

   and create `~/cyclone_peers.xml` listing the IP address of each other machine:

   ```xml
   <CycloneDDS>
     <Domain>
       <Discovery>
         <Peers>
           <Peer Address="xxx.xx.xx.xx"/>
         </Peers>
       </Discovery>
     </Domain>
   </CycloneDDS>
   ```

6. **Clone the repository**:

   ```bash
   git clone https://github.com/jsdgbernardo/thesis_cart.git ~/thesis_cart
   ```

7. **Upload the Arduino firmware** (`motor_control.ino`, in the thesis documentation) with the Arduino IDE.

## Build

```bash
cd ~/thesis_cart

# whole workspace (symlink-install so edits to Python files and configs take effect without rebuilding)
colcon build --symlink-install

# or specific packages
colcon build --packages-select price camera model
colcon build --packages-select path_planning chassis
colcon build --packages-select collision_avoidance intercart_comms simple_motion

source install/setup.bash
```

## Running the whole system

Start each command in its own terminal (each terminal needs `source install/setup.bash`). On the real cart, the commands are spread over the Raspberry Pis; the machines find each other through Cyclone DDS.

1. **Robot base** (robot state publisher, `twist_mux`, LiDAR, motor controller):

   ```bash
   ros2 launch chassis launch_robot.launch.py
   ```

2. **Localisation and navigation** (map server, AMCL, Nav2). Run from the `thesis_cart` folder so that the relative map path resolves:

   ```bash
   ros2 launch path_planning launch_planner.launch.py astar:=true
   ```

3. **Shopping list and route planning** (also starts rosbridge on port 9090):

   ```bash
   ros2 launch path_planning launch_path.launch.py planner:=metaheuristic
   ```

   `planner` can be `brute_force`, `heuristic` or `metaheuristic`.

4. **Price calculation** (weight sensor, camera and YOLO model):

   ```bash
   ros2 launch price launch_price.launch.py
   ```

5. **Collision avoidance**:

   ```bash
   ros2 run collision_avoidance collision_avoidance_node --ros-args --params-file src/collision_avoidance/config/collision_params.yaml
   ```

6. **Web app** on a computer on the same network (see the [thesis_app README](https://github.com/jsdgbernardo/thesis_app)): set the cart's IP address in `src/ros/rosConnection.js`, then

   ```bash
   npm install
   npm run dev -- --host
   ```

   and open the printed address on a phone.

7. **Try it**: tap *Speak* in the app and say an item name (or `ros2 topic pub --once /add_items std_msgs/String "data: 'apple'"`). The list, route and receipt update as items are added and put in the basket.

Details, options and troubleshooting for each part are in [README_Price.md](README_Price.md), [README_Path.md](README_Path.md) and [README_Collision.md](README_Collision.md).

## Simulation

The robot can be simulated in Gazebo Fortress without hardware:

```bash
ros2 launch chassis launch_sim.launch.py            # Gazebo + RViz
ros2 launch chassis launch_sim.launch.py rviz:=false

# drive it with the keyboard
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/diff_drive/cmd_vel_unstamped
```

In RViz, change the fixed frame from `map` to `odom`, add **RobotModel** (description topic `/robot_description`) and **TF**. Wheel positions and velocities are published on `/joint_states` and odometry on `/diff_drive/odom`.

## Making a map

To map a new store with `slam_toolbox` (see [README_Path.md](README_Path.md)):

```bash
ros2 launch chassis launch_robot.launch.py
ros2 launch chassis online_async_launch.py
```

Drive the cart around, save the map from the slam_toolbox RViz plugin, and place the files in `map/`.

## Authors

| Subsystem | Author | Contact |
| :--- | :--- | :--- |
| Robot base, ROS 2, path planning, web app | Jonathan Simon D. Bernardo | jonathan.bernardo@student.ateneo.edu |
| Price calculation, object detection model | Lorraine Pearl B. Malubag | lorraine.malubag@student.ateneo.edu |
| Motor control and calibration | Caitlin Bernadette T. Villanueva | caitlin.villanueva@student.ateneo.edu |
