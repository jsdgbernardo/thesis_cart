# Aisle Assist: Semi-Autonomous Smart Shopping Cart (Multi-Goal Path Planning)

The path planning subsystem takes the shopper's shopping list, decides **in which order** to visit the items, and computes the **route** through the store so the cart can drive from its current position to every item. It is a multi-goal planning problem (a travelling salesman problem over the store map), so several ordering algorithms are implemented and compared on path length and computation time:

| Approach | Planner option | Idea | Cost of ordering |
| :--- | :--- | :--- | :--- |
| Brute force | `brute_force` | Tries every possible order of items and keeps the shortest route | O(n!) |
| Greedy heuristic | `heuristic` | Always drives to the nearest remaining item next | O(n²) path queries |
| Meta-heuristic (genetic algorithm) | `metaheuristic` | Evolves a population of orders using tournament selection, crossover and mutation | Population size `max(15, 3n)`, generations `max(30, 8n)` |
| Ant colony optimisation | (node `ant_colony_node`, run manually) | Simulated ants build orders guided by pheromone and distance | `max(10, 3n)` ants, `max(20, 6n)` iterations |

The path between two points is not computed by these nodes themselves. Each node asks **Nav2's planner server** (`ComputePathToPose` action) for a path between two poses on the map, using the path length as the cost. Nav2 can be run with its default grid planner (**Dijkstra**, `use_astar: false`) or with **A\*** (`nav2_astar.yaml`), which allows the effect of the point-to-point planner to be compared as well.

Part of the [Semi-Autonomous Shopping Cart](README.md).
## How it works

```
 Web app (voice) ── /add_items (String) ──► items_manager_node
                                                │ matches item names from grocery_items.json
                                                ▼
                                       /shopping_list (String, "milk,sugar,onion")
                                                │
          /amcl_pose (current position) ───────►│
                                                ▼
                       planner node (brute_force | heuristic | metaheuristic | ant_colony)
                                                │  for every candidate leg:
                                                │    ComputePathToPose action ──► Nav2 planner_server (Dijkstra or A*)
                                                ▼
                         /best_path (nav_msgs/Path)    /goal_order (JSON {"order": [...], "cost": m})
                                                │
                                                ▼
                         RViz  and  web app map view (green line)
```

1. **Items manager** (`items_manager.py`) listens on `/add_items`. The text (e.g. transcribed speech) is lower-cased and every item name from `grocery_items.json` that appears in it (with `_` read as a space) is added to the shopping list. Unknown text is reported on `/item_error`. The full list is published on `/shopping_list`. When an item is removed (`/remove_items`) it moves to the cart list published on `/shopping_cart`.
2. **Planner node** receives the list, looks up each item's `x_coordinate` / `y_coordinate` in `grocery_items.json`, takes the current pose from `/amcl_pose` (if no pose has been received yet, a fixed fallback start pose is published on `/initialpose`), and runs its ordering algorithm in a background thread.
3. The result is published as the complete path (`/best_path`, transient-local so late subscribers such as RViz still receive it) and as the visiting order with the total cost in metres (`/goal_order`).
4. Each run is also appended to a log file in the working directory (`brute_force.txt`, `heuristic.txt`, `metaheuristic.txt`) with: number of items, order, path length in metres, and computation time in seconds.

## Files in this subsystem

### `src/path_planning/` (ROS 2 Python package)

| File | Role |
| :--- | :--- |
| `path_planning/items_manager.py` | `items_manager_node`: builds the shopping list from `/add_items`, publishes `/shopping_list`, `/shopping_cart`, `/item_error` |
| `path_planning/brute_force_node.py` | `brute_force_node`: tries all permutations |
| `path_planning/heuristic_node.py` | `heuristic_node`: greedy nearest-next ordering |
| `path_planning/meta_heuristic_node.py` | `meta_heuristic_node`: genetic algorithm |
| `path_planning/ant_colony_node.py` | `ant_colony_node`: ant colony optimisation (`alpha=1`, `beta=3`, evaporation `0.5`) |
| `path_planning/kidnap_test_node.py` | `kidnap_test_node`: kidnapped-robot test; calls AMCL global localisation and times how long the pose takes to converge to a known position |
| `launch/launch_planner.launch.py` | Starts localisation (map server + AMCL), publishes the initial pose, then starts Nav2 navigation (Dijkstra, or A\* with `astar:=true`) |
| `launch/launch_path.launch.py` | Starts rosbridge, `items_manager_node` and the chosen planner (`planner:=...`) |
| `launch/test.py` | Automated benchmark: launches the planner and runs a series of increasingly large shopping lists |
| `setup.py`, `package.xml` | Package definition and executables |

### Files from other packages that this subsystem depends on

| File | Role |
| :--- | :--- |
| `src/price/items/grocery_items.json` | Item names and their map coordinates (shared with the price subsystem) |
| `src/chassis/launch/localization_launch.py` | Map server + AMCL localisation |
| `src/chassis/launch/navigation_launch.py` | Nav2 navigation stack with the Dijkstra planner |
| `src/chassis/launch/navigation_astar.py` | Nav2 navigation stack with the A\* planner |
| `src/chassis/config/nav2_params.yaml` | Nav2 parameters (planner `NavfnPlanner`, `use_astar: false`, costmaps, controller) |
| `src/chassis/config/nav2_astar.yaml` | Same, with A\* enabled |
| `src/chassis/config/mapper_params_online_async.yaml`, `launch/online_async_launch.py` | slam_toolbox mapping (online, asynchronous, 0.05 m per pixel) |
| `src/chassis/launch/launch_robot.launch.py`, `rplidar.launch.py` | Robot state publisher, LiDAR and motor control, needed for mapping and localisation on the real cart |
| `map/processed.yaml`, `processed.pgm`, `processed.data`, `processed.posegraph` | The final store map used for localisation (`initial.*` is the first version) |
| `map_draft/`, `map_old/` | Earlier mapping attempts |
| `rosbag/` | Recorded runs |
| `brute_force.txt`, `heuristic.txt`, `metaheuristic.txt`, `antcolony.txt`, `kidnaptest.txt` | Benchmark logs (number of items, order, path length, computation time) |

### Topics

| Topic | Type | Direction |
| :--- | :--- | :--- |
| `/add_items` | `std_msgs/String` | in: items to add (from the web app or `ros2 topic pub`) |
| `/remove_items` | `std_msgs/String` | in: item to remove from the list (moved to the cart) |
| `/shopping_list` | `std_msgs/String` | out: comma-separated list of item keys |
| `/shopping_cart` | `std_msgs/String` | out: items already in the cart |
| `/item_error` | `std_msgs/String` | out: text that matched no item |
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | in: current cart position |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | out: fallback initial pose |
| `/best_path` | `nav_msgs/Path` | out: complete route |
| `/goal_order` | `std_msgs/String` (JSON) | out: order of items and total cost |
| `compute_path_to_pose` | `nav2_msgs/action/ComputePathToPose` | action client (override with the `action_name` parameter) |

## How to run

### Prerequisites

Ubuntu 22.04 with ROS 2 Humble (see the [main README](README.md) for the base setup), plus:

```bash
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-twist-mux \
                 ros-humble-slam-toolbox ros-humble-tf-transformations \
                 ros-humble-rosbridge-server
```

Build the workspace and source it:

```bash
cd ~/thesis_cart
colcon build --symlink-install
source install/setup.bash
```

On the real cart, the robot (`ros2 launch chassis launch_robot.launch.py`) and LiDAR must already be running so that `/scan`, odometry and the transforms exist. In simulation use `ros2 launch chassis launch_sim.launch.py`.

### 1. Localisation and Nav2 (terminal 1)

```bash
# Dijkstra (default)
ros2 launch path_planning launch_planner.launch.py

# A*
ros2 launch path_planning launch_planner.launch.py astar:=true
```

This loads `map/processed.yaml` (relative to the directory you launch from, so run it from the `thesis_cart` folder), starts AMCL, publishes the initial pose at the fixed start point, and then starts Nav2. Wait until Nav2 reports it is active.

### 2. Items manager and planner (terminal 2)

```bash
ros2 launch path_planning launch_path.launch.py planner:=brute_force
ros2 launch path_planning launch_path.launch.py planner:=heuristic
ros2 launch path_planning launch_path.launch.py planner:=metaheuristic
```

`planner` defaults to `brute_force`. This also starts the rosbridge WebSocket server (port 9090) used by the web app. The ant colony planner is not part of this launch file; run it in place of a planner with:

```bash
ros2 run path_planning items_manager_node
ros2 run path_planning ant_colony_node
```

### 3. Add items (terminal 3, or use the web app)

```bash
ros2 topic pub --once /add_items std_msgs/String "data: 'apple'"
ros2 topic pub --once /add_items std_msgs/String "data: 'chicken leg and onion and sugar'"
```

Item names are the keys in `grocery_items.json` (e.g. `chicken_leg`, `onion`, `string_beans`, `piattos`, `milk`, `sugar`). Every time the list changes the planner recomputes the route.

Check the result:

```bash
ros2 topic echo /goal_order
ros2 topic echo /best_path --once
```

To view the route, open RViz2, set the fixed frame to `map`, and add a **Map**, a **Path** (topic `/best_path`) and the robot pose. The route is also drawn on the map in the [thesis_app](https://github.com/jsdgbernardo/thesis_app) web app.

### Benchmark and tests

```bash
# automated comparison run (launches the metaheuristic planner and feeds growing shopping lists)
python3 src/path_planning/launch/test.py

# kidnapped-robot test: triggers global localisation and times convergence
ros2 run path_planning kidnap_test_node
```

Results are appended to the `.txt` logs in the directory where the node was started. Brute force becomes impractical quickly: in the recorded runs 5 items took roughly 30 seconds and 6 items took 9 to 15 minutes, while the heuristic and metaheuristic logs contain runs of up to 15 items (see `heuristic.txt` and `metaheuristic.txt` for path lengths and computation times).

## Mapping (creating a new store map)

Mapping uses `slam_toolbox` in online asynchronous mode (continuous scans, always using the newest). It can be installed on the development PC.

```bash
sudo apt install ros-humble-slam-toolbox

# robot state publisher, LiDAR and motors must be running (launch_robot.launch.py)
ros2 launch chassis online_async_launch.py
# or explicitly:
ros2 launch slam_toolbox online_async_launch.py slam_params_file:=./src/chassis/config/mapper_params_online_async.yaml
```

Drive the cart around the store (for example with `teleop_twist_keyboard`), then use the slam_toolbox RViz plugin to **save the map** (a `.pgm`/`.yaml` map for localisation) and **serialise** it (`.data`/`.posegraph`). The map resolution is 0.05 m per pixel. Put the files in `map/` and point `launch_planner.launch.py` (the `map` launch argument) to the new `.yaml`.

To try localisation with a specific map by itself:

```bash
ros2 launch chassis localization_launch.py use_sim_time:=false map:=map/processed.yaml
ros2 launch chassis navigation_launch.py use_sim_time:=false map_subscribe_transient_local:=true
```

## Adding or moving an item location

Each item in `src/price/items/grocery_items.json` has `x_coordinate` and `y_coordinate` in metres in the `map` frame. To find the coordinates for a shelf, drive the cart to it and read `ros2 topic echo /amcl_pose --once`, then edit the JSON and rebuild (`colcon build --packages-select price`, or use `--symlink-install`).

## Authors

| Author | Contact |
| :--- | :--- |
| Jonathan Simon D. Bernardo | jonathan.bernardo@student.ateneo.edu |
