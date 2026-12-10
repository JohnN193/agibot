# Model viam:agibot:x2

Generic component for the whole [AgiBot X2](https://x2-aimdk.agibot.com/en/latest/about_agibot_X2/part_name.html):
motion control status, mode switching, preset motions and raw joint states, through the AimDK's ROS 2
interfaces. It has no frame.

## Configuration

```json
{}
```

No attributes. The module's motion control input source is named `sdk_viam` with priority 40; set the
`AIMDK_INPUT_SOURCE` and `AIMDK_INPUT_PRIORITY` environment variables on the module to change them.

## Motion modes

The X2's motion controller only takes each kind of command in certain modes:

| Mode                     | What it is | What this module can command |
|--------------------------|------------|------------------------------|
| `PASSIVE_DEFAULT`        | Joints unpowered (soft e-stop) | nothing |
| `DAMPING_DEFAULT`        | Joints damped | nothing |
| `JOINT_DEFAULT`          | Position-controlled stand | nothing |
| `STAND_DEFAULT`          | Balancing stand, ready to walk | `x2-base` |
| `LOCOMOTION_DEFAULT`     | Walking | `x2-base` |
| `HEAD_ONLY`              | Head control (X2 Ultra models) | `x2-head` |
| `UPPERBODY_REMOTE_SPLIT` | Head, arms and hands under external control | `x2-left-arm`, `x2-right-arm`, grippers |

To get a robot hanging limp in its stand up, go `PASSIVE_DEFAULT` → `JOINT_DEFAULT` (the legs stiffen) → `STAND_DEFAULT` (the robot balances; let the feet take its weight). On the remote that is LT+A, then RT+A. The robot refuses `STAND_DEFAULT` straight from `PASSIVE_DEFAULT`, and refuses `JOINT_DEFAULT` and `STAND_DEFAULT` from `DAMPING_DEFAULT`, so from damping go back to `PASSIVE_DEFAULT` first. `START_UP` (dpad up+Y) only gets the robot up from the floor. Unplug the charger first: the robot won't stand while it is charging, and its refusals don't say that is why.

Components fail with a message naming the mode they need, unless they have `auto_mode: true`, in which
case they switch the robot themselves. Switching modes moves the robot, so make sure it is standing
safely (or on its stand) before you switch.

Motion control only acts on commands from its active input source: the live one with the highest priority.
The remote controller registers as `rc` with priority 80 and stays active while its receiver is connected,
even with the remote switched off, so it outranks this module (`sdk_viam`, priority 40). Arm, head, gripper
and walking commands then fail with a message saying the remote has control. Disconnect the remote, or set
`AIMDK_INPUT_PRIORITY` above 80 in the module's `env` (the remote then can't override Viam while Viam is
sending commands). The robot also refuses to stand while it is charging.

## GetStatus

Returns what the `status` command below returns, so the motion mode shows wherever a resource's
status does, without a DoCommand. If the robot is not reporting its state, the result is
`{"error": "..."}`.

## DoCommand

| Command         | Arguments | Description |
|-----------------|-----------|-------------|
| `status`        |           | Mode and mode status, FSM state, body pose (`stand`, `sit`, `falling`...), walking speed mode, active input source, each joint group's state (`ok`, `damping`, `power_down`, `disabled`, `disconnected`) and any joint error codes. |
| `get_mode`      |           | The current motion mode. |
| `set_mode`      | `mode`    | Switch motion mode (`SetMcAction`). Leaving `UPPERBODY_REMOTE_SPLIT`/`HEAD_ONLY` also stops this module's upper body stream. The robot refuses some switches, for example after a fall, and the error says why. |
| `joint_states`  | `groups` (`arm`, `leg`, `waist`, `head`; default all) | Position, velocity, effort and error code of each joint. |
| `input_source`  |           | The input source that currently controls the robot (`GetCurrentInputSource`). |
| `preset_motion` | `motion` (`raise`, `wave`, `handshake`, `airkiss` or a motion id), `arm` (`left`/`right`, default `right`), `interrupt` (false) | Play a built-in arm motion (`SetMcPresetMotion`). Needs `STAND_DEFAULT`. |
| `hand_type`     |           | Which end effector each wrist has (`gripper`, `dexterous_hand`, `none`). |
| `release`       |           | Stop streaming upper body commands. The next arm, head or gripper move starts again from the measured pose. |
| `ros_graph`     | `prefix` (optional topic/service prefix) | The ROS topics, services and nodes the module can see, plus its ROS environment and whether `aimdk_msgs` imports. Works without the AimDK workspace, for diagnosing setup. |
| `ros_stats`     | `seconds` (optional, at most 10) | `read`: for each topic the module has subscribed to, how many messages components have read and how many of those had to be unpacked. With `seconds`, also `rates`: every message on those topics is counted for that long, giving each topic's real rate, its mean size, and the rate through each of the module's nodes. Counting costs what the module otherwise avoids, so it is for diagnosing. |

```json
{"command": "set_mode", "mode": "UPPERBODY_REMOTE_SPLIT"}
```
