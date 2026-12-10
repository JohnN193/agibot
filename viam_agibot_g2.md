# Model viam:agibot:g2

Generic component for whole-robot status and the GDK's SLAM, map and navigation interfaces. It has
no frame.

## Configuration

```json
{}
```

| Name                   | Type  | Inclusion | Description                                                   |
|------------------------|-------|-----------|---------------------------------------------------------------|
| `navigate_timeout_sec` | float | Optional  | How long `navigate` and `relative_move` wait (default `300`). |

## GetStatus

Returns what the `status` command below returns, so the motion control mode shows wherever a
resource's status does, without a DoCommand.

## DoCommand

| Command          | Arguments                                                        | Description |
|------------------|------------------------------------------------------------------|-------------|
| `status`         |                                                                  | `RobotBody` whole-body status (arm, end effector, waist, lift, neck and chassis errors, e-stops) and `MotionControl` status (mode `stop`/`servo`/`planning`, error, collision pairs). |
| `joint_states`   |                                                                  | Position, velocity and effort of every joint the robot reports. |
| `joint_control`  | `joint_names`, `positions_rad`, `velocity_rad_per_sec` (0.35), `life_time_sec` (1) | One raw `MotionControl.joint_control_request`. No limit checks. |
| `slam_state`, `start_mapping`, `stop_mapping`, `odom` |                             | `Slam` state, mapping and odometry. |
| `maps`, `current_map` |                                                             | `Map.get_all_map` and `Map.get_curr_map`. |
| `switch_map`     | `map_id`                                                         | `Map.switch_map`. Don't switch maps while navigating. |
| `navigate`       | `x_m`, `y_m`, `yaw_deg`, `wait` (true)                           | `Pnc.normal_navi` to a pose in the map. With `wait`, returns when the task ends. |
| `relative_move`  | `x_m`, `y_m`, `yaw_deg`, `wait` (true)                           | Move relative to the robot's current pose (`Pnc.relative_move`). |
| `task_state`     |                                                                  | The current navigation task: state (`idle` ... `success`), type and message. |
| `cancel_task`, `pause_task`, `resume_task` |                                        | Control the current navigation task. |
| `clear_errors` | `hal` (bool, default false), `control_mode` (1 position, 2 Cartesian impedance, 3 joint impedance) | Clear the motion controller's error state after a collision or force-limit trip ("Joint position control is braked"). `hal: true` also resets motor (HAL) faults; `control_mode` then sets the arms' control mode. Each step runs even if an earlier one fails (the GDK raises when there is no motion-control error). Move whatever is pressing on the arm away first, or it trips again. Returns the motion control status afterwards. |

```json
{"command": "navigate", "x_m": 2.0, "y_m": 0.5, "yaw_deg": 90}
```

Map deletion (`Map.remove_map`) is deliberately not exposed.
