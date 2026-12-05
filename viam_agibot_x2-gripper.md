# Models viam:agibot:x2-left-gripper and x2-right-gripper

Viam `gripper` components for the X2's OmniPicker claws. They command the claw through the upper body
command (`hand_sub_mode` 1, so the robot must be in `UPPERBODY_REMOTE_SPLIT`) and read
`/aima/hal/joint/hand/state`. Dexterous OmniHands are not supported yet.

`grab` closes to `closed_position` and returns true when the claw stalls on something; `open` goes to
`open_position`. Both wait up to `settle_sec` for the claw to stop moving. `is_holding_something` is
true while the claw reports a stall.

## Configuration

```json
{}
```

| Name              | Type  | Inclusion | Description |
|-------------------|-------|-----------|-------------|
| `open_position`   | float | Optional  | Claw position for `open`, 0 (closed) to 1 (open) (default `1`). |
| `closed_position` | float | Optional  | Claw position for `grab` (default `0`). |
| `settle_sec`      | float | Optional  | How long `open` and `grab` wait for the claw (default `3`). |
| `auto_mode`       | bool  | Optional  | Switch to `UPPERBODY_REMOTE_SPLIT` instead of failing (default `false`). |

## DoCommand

| Command        | Arguments  | Description |
|----------------|------------|-------------|
| `state`        |            | Position, velocity, effort, state (`reached`, `moving`, `stalled`, `dropped`) and fault. |
| `set_position` | `position` | Move the claw to a position between 0 (closed) and 1 (open). |
