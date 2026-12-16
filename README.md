# ros2_msiRobotBehavior

C++ behaviors for the MSI robot, separated from `msi_robot_gui`.

| Package | Content |
|---|---|
| `msi_robot_behavior` | C++ nodes `algorithm_task` (task dispatcher) and `behavior_move_to_target` (MoveTo action server) |
| `msi_robot_behavior_interfaces` | `action/Task.action`, `action/MoveTo.action` (rosidl requires a lower-case package name, so the interfaces live here) |

## Architecture

```
msi_robot_gui ──Task──▶ algorithm_task ──MoveTo──▶ behavior_move_to_target ──▶ cmd_vel / ackermann_cmd
            /msi_algorithm/task        /msi_behavior/move_to                 ◀── /odom
```

`algorithm_task` receives the GUI command (`Task.goal.task`) and decides which behavior runs it:

| task | executed by |
|---|---|
| `move_to` | `behavior_move_to_target` (targets, drive mode and speed limits are forwarded) — GUI "Set target" |
| `path_follow` | `behavior_path_follow` (all points of the path) — GUI "Assign path" |
| `stop` | cancels the running behavior (robot stops), succeeds immediately |
| other | goal rejected |

* Only one task runs at a time; a new task replaces the running one (the old task is aborted with "preempted").
* Canceling a task (GUI Stop) cancels the behavior, which publishes zero velocity.
* If the behavior node is not running, the task is aborted with a message shown in the GUI log.

### Adding a behavior

1. Write the behavior node (like `behavior_move_to_target.cpp`) and add it to `CMakeLists.txt` and `launch/behavior.launch.py`.
2. In `src/algorithm_task.cpp` write a class derived from `ActionAdapter<YourAction>` (see `MoveToAdapter` / `PathFollowAdapter`) that converts the Task goal and the behavior feedback, and register it with `add_behavior()` in the `AlgorithmTask` constructor.
3. If the behavior needs new parameters, add fields to `Task.action`.

## MoveTo

`behavior_move_to_target` subscribes `/odom` and publishes `cmd_vel` (Twist) or
`ackermann_cmd` (AckermannDriveStamped, when `drive_mode == "Ackermann"`),
using the same proportional controller that used to run inside the GUI.

* Feedback: current target index, distance, commanded linear/angular speed.
* A new goal replaces the running one (the GUI re-sends the remaining route when targets are added while moving).
* Cancel publishes zero velocity.

## PathFollow

`behavior_path_follow` (action `/msi_behavior/path_follow`) drives along the polyline
`[robot position] + path` without stopping at intermediate points and stops at the last one.
It steers to a point `lookahead` metres ahead on the path (closest-point progress, searched
forward only), with the same speed rules as MoveTo (slow down on large heading error and
when the remaining path is shorter than `slow_distance`). Parameters: `config/path_follow.yaml`.

* Feedback: index of the next path point, distance to it, remaining path length, commanded speed.
* A new goal replaces the running one; cancel publishes zero velocity.

## Build / Run

```bash
cd ~/code/jazzy_ws
colcon build --symlink-install
source install/setup.bash

# terminal 1: algorithm_task + behaviors (add use_sim_time:=true for Isaac Sim)
ros2 launch msi_robot_behavior behavior.launch.py

# terminal 2: GUI
ros2 run msi_robot_gui robot_ui
```

Command line test:

```bash
ros2 action send_goal --feedback /msi_algorithm/task msi_robot_behavior_interfaces/action/Task \
  "{task: move_to, targets: [{x: 2.0, y: 0.0}, {x: 2.0, y: 2.0}], drive_mode: Twist}"
ros2 action send_goal --feedback /msi_algorithm/task msi_robot_behavior_interfaces/action/Task \
  "{task: path_follow, targets: [{x: 2.0, y: 0.0}, {x: 3.0, y: 1.0}, {x: 3.0, y: 3.0}], drive_mode: Twist}"
ros2 action send_goal /msi_algorithm/task msi_robot_behavior_interfaces/action/Task "{task: stop}"

# MoveTo directly (bypassing algorithm_task)
ros2 action send_goal --feedback /msi_behavior/move_to msi_robot_behavior_interfaces/action/MoveTo \
  "{targets: [{x: 2.0, y: 0.0}], drive_mode: Twist}"
```
