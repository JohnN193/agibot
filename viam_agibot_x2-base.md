# Model viam:agibot:x2-base

A Viam `base` that walks the X2 by streaming `/aima/mc/locomotion/velocity` at 50 Hz. The robot has to
be in `STAND_DEFAULT` or `LOCOMOTION_DEFAULT` (or set `auto_mode`).

- `set_velocity` and `set_power` walk until `stop` (or a new command). `linear.y` is forward,
  `linear.x` is to the right, `angular.z` is counterclockwise.
- `move_straight` and `spin` walk at the given speed for distance / speed seconds, then stop. Walking
  is open-loop, so the robot covers roughly, not exactly, the distance or angle asked for.
- The robot clamps speeds to its current speed mode (low by default: forward -1.0 to 0.8 m/s,
  sideways ±1.0 m/s, turning ±1.0 rad/s), and doesn't start moving below about 0.1 m/s forward,
  0.5 m/s sideways or 0.05 rad/s turning.
- The remote controller outranks this module: while it is in use, these commands are ignored.

## Configuration

```json
{}
```

| Name                       | Type  | Inclusion | Description |
|----------------------------|-------|-----------|-------------|
| `max_forward_m_per_sec`    | float | Optional  | Forward speed cap, and full power for `set_power` (default `0.8`). |
| `max_lateral_m_per_sec`    | float | Optional  | Sideways speed cap (default `1.0`). |
| `max_angular_degs_per_sec` | float | Optional  | Turning speed cap (default `57.3`, 1 rad/s). |
| `auto_mode`                | bool  | Optional  | Switch to `STAND_DEFAULT` instead of failing (default `false`). |

## DoCommand

`{"command": "speed_status"}` returns the robot's walking speed mode and bounds.
