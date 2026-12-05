# Model viam:agibot:g2-base

Viam `base` for the G2's wheeled chassis, through the GDK's navigation (`Pnc`) tasks.

The GDK has no chassis velocity interface, so:

- `move_straight` and `spin` start a relative navigation move (`Pnc.relative_move`) and wait for it
  to finish. The navigation stack chooses the speed, so the requested velocity only sets the direction.
  If the installed GDK has no `relative_move`, the module turns the offset into a pose in the
  odometry frame and uses `Pnc.normal_navi`.
- `set_velocity` and `set_power` are not supported.
- `stop` cancels the current navigation task.

Navigation needs the robot localized on a map; see the `g2` component's `slam_state`.

## Configuration

```json
{}
```

| Name               | Type  | Inclusion | Description |
|--------------------|-------|-----------|-------------|
| `move_timeout_sec` | float | Optional  | Longest a move may take (default `60`). |

## DoCommand

| Command      | Arguments                | Description |
|--------------|--------------------------|-------------|
| `move`       | `x_m`, `y_m`, `yaw_deg`  | One relative move, including sideways (the chassis can move laterally). |
| `task_state` |                          | The current navigation task. |
