# Models viam:agibot:g2-left-gripper and g2-right-gripper

Viam `gripper` components for the G2's end effectors, through `RobotBody.direct_move("gripper", ...)`.
Position is commanded from 0.0 to 1.0.

`direct_move` takes both sides in one call. Each command includes the other side's last command
(if this module sent one), so moving one gripper doesn't release the other.

`grab` closes and returns whether something is held. That's a guess from effort: the gripper is
holding something if any of its motors reports at least `holding_effort` N·m once it stops.

## Configuration

```json
{
  "open_position": 0.0,
  "closed_position": 1.0
}
```

| Name              | Type  | Inclusion | Description |
|-------------------|-------|-----------|-------------|
| `open_position`   | float | Optional  | Position for `open` (default `0.0`). |
| `closed_position` | float | Optional  | Position for `grab` (default `1.0`). Swap the two if your end effector runs the other way. |
| `velocity`        | float | Optional  | `joint_velocity` sent with each command (default `0.2`). |
| `effort`          | float | Optional  | `joint_effort` sent with each command (default `0.0`). |
| `holding_effort`  | float | Optional  | Effort, in N·m, above which `grab` reports holding (default `0.3`). |
| `settle_sec`      | float | Optional  | Longest `open` and `grab` wait for the gripper to stop (default `3`). |

## DoCommand

| Command        | Arguments  | Description |
|----------------|------------|-------------|
| `set_position` | `position` | Move to a position from 0.0 to 1.0. |
| `state`        |            | The raw end-effector state: motors' position (degrees), velocity, effort, current, temperature and errors. |
