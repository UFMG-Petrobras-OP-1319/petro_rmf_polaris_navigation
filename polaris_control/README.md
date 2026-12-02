# Espeleo Control 2 - ROS 2 Vector Field Controller

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-blue)
![License](https://img.shields.io/badge/License-MIT-green)

Robot controller package based on vector fields. It is designed to guide a robot along a reference path sent by the [planner](https://github.com/ITVRoC/polaris_planning) while reactively avoiding obstacles. The package also includes a simple simulation node to test and demonstrate the controller.

The obstacle avoidance implementation is based on the paper: [Vector field for curve tracking with obstacle avoidance](https://ieeexplore.ieee.org/document/9992435) by Nunes, A. H. D., et al. (2022).

## Installation

### Prerequisites
- ROS 2 Jazzy (or current distribution)
- `colcon`
- A functional ROS 2 workspace

### Installation Steps

1.  Navigate to the `src` folder of your ROS 2 workspace, or if you don't have a workspace, create one:
    ```bash
    mkdir -p ~/espeleo_ws/src
    cd ~/espeleo_ws/src
    ```

2.  Clone this repository:
    ```bash
    git clone [https://github.com/ITVRoC/polaris_control.git](https://github.com/ITVRoC/polaris_control.git)
    ```
3. Install dependencies
    ```bash
    cd ~/espeleo_ws
    rosdep install -i --from-paths src/polaris_control --rosdistro $ROS_DISTRO -y
    ```
    
4.  Build the package:
    ```bash
    cd ~/espeleo_ws
    colcon build --symlink-install
    ```
    
5.  Source the workspace:
    ```bash
    source install/setup.bash
    ```

## How to Use

To run a full demonstration including the controller, path planner (you must have the [planner](https://github.com/ITVRoC/polaris_planning) compiled in the same workspace), robot simulator, and RViz2, use the provided launch file:

```bash
ros2 launch polaris_control demo.xml
```

This will start all the necessary nodes, and you will be able to see the simulated robot (red sphere) following a path (white spheres) and avoiding an obstacle (blue sphere).

## Package Nodes

This package contains two main nodes:

### 1. `vector_field_controller`

This is the main control node. It generates velocity commands (`geometry_msgs/msg/Vector3`) to make the robot follow a path and avoid obstacles.

#### Subscribed Topics
- **`path_topic_name`** (`nav_msgs/msg/Path`, default: `ref_path`): The reference path for the robot to follow.
- **`pose_topic_name`** (`tf2_msgs/msg/TFMessage` or `nav_msgs/msg/Odometry`, default: `tf`): The robot's current pose. The type is configurable via the `pose_topic_type` parameter.
- **`closest_obstacle_topic_name`** (`geometry_msgs/msg/Point`, default: `closest_obstacle`): The position of the nearest obstacle (`obstacle_mode: closest_point`).
- **`obstacle_points_topic_name`** (`sensor_msgs/msg/PointCloud2`, default: `obstacle_points`): Obstacle points in the scan frame, published by `closest_obstacle_detector` for every scan (`obstacle_mode: point_set`).

#### Published Topics
- **`cmd_vel_topic_name`** (`geometry_msgs/msg/Vector3`, default: `cmd_vel`): The calculated velocity command for the robot.
- **`/visualization_command`** (`visualization_msgs/msg/Marker`): Visualizes the current field vector as an arrow in RViz, originating from the robot's position.

#### Services Called
- **`is_path_closed_service_name`** (`std_srvs/srv/Trigger`, default: `is_path_closed`): Queries a service (usually provided by the planning node) to determine if the reference path is closed or open.

#### Parameters
- `speed_ref` (double, default: 0.5): The robot's reference speed in m/s.
- `convergence_gain` (double, default: 5.0): Gain that adjusts how quickly the robot converges to the path.
- `flag_follow_obstacle` (bool, default: `true`): **Main flag to enable or disable the obstacle avoidance logic.**
- `lambda` (double, default: 0.4): The desired distance to circumnavigate an obstacle (in meters).
- `switch_dist` (double, default: 0.55): Activation distance (`D_in` in the paper). Below this distance, the obstacle avoidance field is fully activated.
- `switch_dist_outer` (double, default: 0.7): Transition distance (`D_in^0` in the paper). Between `switch_dist` and `switch_dist_outer`, the field is a smooth blend of the path-following and avoidance fields. Keep `switch_dist` clearly above `lambda` so the avoidance field has room to converge.
- `obstacle_mode` (string, default: `closest_point`): `closest_point` circles the single closest obstacle point of the paper. `point_set` avoids every relevant point (below).
- `obstacle_timeout` (double, default: 0.5) and `require_obstacle_data` (bool, default: `false`): obstacle data older than the timeout is ignored; with `require_obstacle_data` the controller publishes a zero vector instead of driving without avoidance.

#### Point-set avoidance (`obstacle_mode: point_set`)

The field math lives in [`include/polaris_control/obstacle_field.hpp`](include/polaris_control/obstacle_field.hpp) (ROS-free) and is covered by unit and closed-loop scenario tests in [`test/test_obstacle_field.cpp`](test/test_obstacle_field.cpp) (pillar, box, wall, 0.65 m door, corridor, gaps, thin pole, U trap, scan noise). Each cycle:

1. **Which points block.** A point blocks when it lies within `corridor_half_width` of the path ahead (`path_gate_lookahead` m), or within it straight ahead of the heading at short range (`heading_reach`). A blocking part makes its whole object blocking (points closer than `link_distance` are one object), and blocking points are remembered for `obstacle_memory_time` s, so a box stays the obstacle while the robot goes around it and its front face drops out of view. Obstacles beside a centered path (door frames, corridor walls) do not block, so the robot keeps narrow passages.
2. **Distance.** The distance to the blocking points is a soft-min (`softmin_beta`), never above the true minimum, so the robot contours the outline of walls, boxes and groups of obstacles instead of circling one point, and the field does not jump when the nearest obstacle changes.
3. **Field.** The paper's switching and circumnavigation field use that distance. The circling side is chosen once on entry (the path's side, or the freer side when the obstacle is head-on) and kept, and reused when avoidance restarts within `side_memory_time` s. The path field fades back in smoothly as it turns away from the obstacle (`exit_ramp`).
4. **Detour clearance.** While detouring (the robot is off its path) motion toward anything closer than `detour_clearance` is removed, completely at `detour_stop`.
5. **Governor.** With `governor_enabled`, the forward speed toward anything within `governor_half_width` of the heading ramps to zero between `governor_caution_gap` and `governor_stop_gap` from the body (`governor_body_extent` from its center); steering is left free.

6. **Blocked.** With `blocked_enabled`, no `blocked_min_progress` m of new progress along the path for `blocked_timeout` s while an obstacle sits on the path ahead makes the controller hold still (zero vector) instead of circling; it resumes once the path ahead stays clear for `blocked_resume_delay` s, or on a new path.

Distances are measured from the point the follower controls, `control_point_offset` ahead of the body center.

**Trying it without the robot.** `ros2 launch polaris_control avoidance_sim.launch.py world:=course rviz:=true` runs the real detector, controller and follower (Scout hardware profile) against [`scripts/avoidance_sim.py`](scripts/avoidance_sim.py), a Scout-sized unicycle with a ray-cast scan in a preset world (`pillar`, `box`, `door`, `corridor_blocked`, `course`; `scan_noise:=0.02` adds noise). `/sim/clearance` is the body's gap to the world. [`test/test_closed_loop_avoidance.py`](test/test_closed_loop_avoidance.py) runs that loop automatically (course reaches the goal, impassable corridor reports `BLOCKED`, no contact).

The controller publishes its state, latched, on `navigation_status_topic_name` (`std_msgs/msg/String`, default `navigation_status`): `IDLE`, `FOLLOWING`, `AVOIDING`, `BLOCKED`, `NO_OBSTACLE_DATA` or `GOAL_REACHED`. See [`config/scout_params.yaml`](config/scout_params.yaml) for the Scout Mini values.

---

### 2. `robot_simulator`

This is a legacy standalone Python node that simulates a robot and an obstacle
for testing and demonstration purposes. Its configurable topic names are
relative, but its TF publisher is not remapped by a robot-aware launch.

#### Subscribed Topics
- **`input_topic`** (`geometry_msgs/msg/Vector3`, default: `cmd_vel`): Receives velocity commands to move the simulated robot.

#### Published Topics
- **`/tf`** (`tf2_msgs/msg/TFMessage`): Publishes the robot's coordinate transformation (from `parent_frame_id` to `child_frame_id`).
- **`marker_topic`** (`visualization_msgs/msg/Marker`, default: `ball_marker`): Publishes a sphere marker to visualize the robot's position in RViz.
- **`closest_obstacle_topic`** (`geometry_msgs/msg/Point`, default: `closest_obstacle`): Publishes the position of a simulated static obstacle.
- **`visual_obstacle_topic`** (`visualization_msgs/msg/Marker`, default: `visual_obstacle`): Publishes a sphere marker to visualize the obstacle in RViz.

#### Parameters
- `parent_frame_id` (string, default: `map`): The parent reference frame for the robot's TF.
- `child_frame_id` (string, default: `base_link`): The child reference frame for the robot's TF.
- `ball_radius` (double, default: 0.1): The radius of the robot's visual marker.
- `obstacle_pos` (double[], default: `[2.1, 2.1, 0.0]`): The [x, y, z] position of the static obstacle.
- `obstacle_radius` (double, default: 0.15): The radius of the obstacle's visual marker.


## Package Nodes (TODO)

Arquivos de referência com alguns métodos já implementados estão em polaris_control/src/TODO

### 3. `Closest Obstacle`

Implementado em `closest_obstacle_detector` (LaserScan): remove o próprio robô (`footprint_*`), agrupa com DBSCAN (`eps` cresce com o alcance via `eps_range_factor`) e publica o ponto mais próximo (`closest_obstacle`, superfície e não centróide) e o conjunto de pontos (`obstacle_points`, PointCloud2 no frame do scan, a cada scan). Falta suportar outros tipos de sensor.

### 4. `Feedback Linearization`

Recebe o comando de vetor velocidade e retorna um comando compatível com robô diferencial (v e omega).

### 5. `Follow corridor` (AVANÇADO)

Deve tratar a entrada de lidar reativamente para movimentar o robô de modo equidistante às paredes.

### 5. `Follow wall` (AVANÇADO)

Deve tratar a entrada de lidar reativamente para movimentar o robô de modo a seguir uma parede a uma distância constante dela.

## Troubleshooting

If you run into the following error while building:

    ```bash
        fatal error: tf2_geometry_msgs/tf2_geometry_msgs.hpp: No such file or directory
        14 | #include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
    ```

Change from .hpp to .h and try again.

## License

This project is licensed under the MIT License - see the LICENSE file for details.

## Contact

Thales Andrade Soares
<thalesasoares02@gmail.com>
Instituto Tecnológico Vale (ITV)
Universidade Federal de Minas Gerais (UFMG)
