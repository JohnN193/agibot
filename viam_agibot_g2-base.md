# Model viam:agibot:g2-base

Viam `base` for the G2's wheeled chassis.

- `set_velocity` and `set_power` drive the chassis directly: the module calls
  `Pnc.request_chassis_control(chassis_control_mode)` at the start of each drive from rest, then sends `Pnc.move_chassis(Twist)`
  at `velocity_rate_hz` until `stop`, a zero velocity, or another move. Viam's linear `y` is
  forward, `x` is right (the chassis can move sideways), and angular `z` is counterclockwise.
  `set_power` scales -1..1 by `max_linear_mps` and `max_angular_deg_per_sec`.
- `move_straight` and `spin` drive the same way at the requested speed (capped at `max_linear_mps`
  and `max_angular_deg_per_sec`) for distance / speed, then stop. They are open loop (no odometry)
  and never use AgiBot's navigation tasks, which refuse to drive near obstacles such as a table
  the robot is approaching on purpose.
- `stop` stops the velocity stream (sending a zero twist) and cancels any navigation task something else started.

The GDK's keyboard teleop example (`examples/python/move_chassis.py` on the robot) always passes
`0` to `request_chassis_control` and re-sends the twist at 50 Hz, so those are the defaults.

## Configuration

```json
{}
```

| Name                      | Type  | Inclusion | Description |
|---------------------------|-------|-----------|-------------|
| `chassis_control_mode`    | int   | Optional  | Mode passed to `Pnc.request_chassis_control` (default `0`). |
| `max_linear_mps`          | float | Optional  | Linear speed at full power (default `0.5`). |
| `max_angular_deg_per_sec` | float | Optional  | Turn rate at full power (default `60`). |
| `velocity_rate_hz`        | float | Optional  | How often the twist is re-sent (default `50`). |

## DoCommand

| Command      | Arguments                | Description |
|--------------|--------------------------|-------------|
| `velocity`   | `x_mps`, `y_mps`, `yaw_deg_per_sec` | Drive in the robot frame (x forward, y left); all zero stops. |
| `chassis_control` | `mode`              | Call `Pnc.request_chassis_control(mode)`, to find the right mode. |
| `task_state` |                          | The current navigation task. |
