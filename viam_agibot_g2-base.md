# Model viam:agibot:g2-base

Viam `base` for the G2's wheeled chassis.

- `set_velocity` and `set_power` drive the chassis directly: the module calls
  `Pnc.request_chassis_control(chassis_control_mode)` once, then sends `Pnc.move_chassis(Twist)`
  at `velocity_rate_hz` until `stop`, a zero velocity, or another move. Viam's linear `y` is
  forward, `x` is right (the chassis can move sideways), and angular `z` is counterclockwise.
  `set_power` scales -1..1 by `max_linear_mps` and `max_angular_deg_per_sec`.
- `move_straight` and `spin` start a relative navigation move (`Pnc.relative_move`) and wait for it
  to finish, so they use odometry. The navigation stack chooses the speed, so the requested velocity
  only sets the direction. If the installed GDK has no `relative_move`, the module turns the offset
  into a pose in the odometry frame and uses `Pnc.normal_navi`. Navigation needs the robot localized
  on a map; see the `g2` component's `slam_state`.
- `stop` stops the velocity stream (sending a zero twist) and cancels the current navigation task.

The GDK (v2.1.0) does not document the values of `request_chassis_control`'s `control_mode`.
The default, `2`, matches the `Pnc` task type "remote_control"; if the chassis does not move,
try other modes with the `chassis_control` DoCommand and set `chassis_control_mode`.

## Configuration

```json
{}
```

| Name                      | Type  | Inclusion | Description |
|---------------------------|-------|-----------|-------------|
| `move_timeout_sec`        | float | Optional  | Longest a navigation move may take (default `60`). |
| `chassis_control_mode`    | int   | Optional  | Mode passed to `Pnc.request_chassis_control` (default `2`). |
| `max_linear_mps`          | float | Optional  | Linear speed at full power (default `0.5`). |
| `max_angular_deg_per_sec` | float | Optional  | Turn rate at full power (default `60`). |
| `velocity_rate_hz`        | float | Optional  | How often the twist is re-sent (default `10`). |

## DoCommand

| Command      | Arguments                | Description |
|--------------|--------------------------|-------------|
| `move`       | `x_m`, `y_m`, `yaw_deg`  | One relative move, including sideways (the chassis can move laterally). |
| `velocity`   | `x_mps`, `y_mps`, `yaw_deg_per_sec` | Drive in the robot frame (x forward, y left); all zero stops. |
| `chassis_control` | `mode`              | Call `Pnc.request_chassis_control(mode)`, to find the right mode. |
| `task_state` |                          | The current navigation task. |
