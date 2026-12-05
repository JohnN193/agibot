# Module agibot

Viam module for the [AgiBot G2](https://www.agibot.com/) (Genie 02) wheeled humanoid, built on the
AgiBot GDK ([docs](https://roboincdev.github.io/d1-max-sdk-documentation/gdk/index.html)).

The GDK only has Python and C++ bindings (plus ROS 2), so this module is written in Python and calls
`agibot_gdk` directly.

## Models

- [`viam:agibot:g2`](viam_agibot_g2.md) - Generic component: whole-body status and errors, raw joint control, SLAM, maps and navigation
- [`viam:agibot:g2-left-arm`](viam_agibot_g2-arm.md) - Left 7-DoF arm
- [`viam:agibot:g2-right-arm`](viam_agibot_g2-arm.md) - Right 7-DoF arm
- [`viam:agibot:g2-head`](viam_agibot_g2-arm.md) - 3-DoF head (neck)
- [`viam:agibot:g2-body`](viam_agibot_g2-arm.md) - 5-DoF waist and legs; frame parent for the arms and head
- [`viam:agibot:g2-left-gripper`](viam_agibot_g2-gripper.md) - Left end effector
- [`viam:agibot:g2-right-gripper`](viam_agibot_g2-gripper.md) - Right end effector
- [`viam:agibot:g2-camera`](viam_agibot_g2-camera.md) - Any one of the head color, head depth, stereo, fisheye and wrist cameras
- [`viam:agibot:g2-lidar`](viam_agibot_g2-lidar.md) - Point clouds from the front, back or chest lidar
- [`viam:agibot:g2-movementsensor`](viam_agibot_g2-movementsensor.md) - Chassis odometry and IMU
- [`viam:agibot:g2-base`](viam_agibot_g2-base.md) - Chassis moves and spins through GDK navigation

## Where it runs

Run viam-server on the G2 itself (the GDK's "local deployment"), or on a PC with the GDK installed
("hybrid deployment", `curl -sSL http://10.42.1.101:8849/install.sh | bash`).

`run.sh` loads the GDK's `env.sh` before starting, from the first of these that exists:

1. `$AGIBOT_GDK_ENV`
2. `/home/agi/app/env.sh`
3. `$HOME/app/env.sh`
4. `/home/agi/.cache/agibot/app/env.sh`
5. `$HOME/.cache/agibot/app/env.sh`

It then makes a virtualenv with `--system-site-packages` (so `agibot_gdk` from the GDK stays importable)
in the module's data directory and installs `requirements.txt` into it. Set `AGIBOT_PYTHON` to use a
different interpreter than `python3`; it has to be the Python version the GDK was built for.

## Example fragment

[`g2_fragment_example.json`](g2_fragment_example.json) configures every model. The arms, head, body and
grippers have frames, so they connect in the frame system:

```
world
└── base                 chassis, on the ground (base_link)
    └── body             waist and legs; its end is arm_base_link (the shoulders)
        ├── left-arm     arm_base_link → left flange (arm_l_end_link)
        │   └── left-gripper   gripper center, 136 mm past the flange
        ├── right-arm    arm_base_link → right flange (arm_r_end_link)
        │   └── right-gripper
        └── head         neck (head_base_link → head_link3)
```

The cameras, lidars and odometry have no frames in the example: the description this module uses has
no camera or lidar mounting offsets.

## Kinematics

The arm, head and body kinematics come from Genie Sim's `G2_NO_GRIPPER.urdf`
([AgibotTech/genie_sim](https://github.com/AgibotTech/genie_sim), MPL-2.0), split into one chain per
model by `tools/extract_chain.py` (`make kinematics`). See [`third_party/genie_sim`](third_party/genie_sim).
Genie Sim notes that G2 hardware revisions differ in joint coordinates (its gripper model, for example,
has the head 136 mm higher), so check the chains against your robot. Each arm model accepts a
`model_path` to use your own URDF.

## Development

```
python3 -m venv .venv && .venv/bin/pip install -r requirements-dev.txt
PATH=.venv/bin:$PATH make test lint
```

The tests run every model against `tests/fake_gdk.py`, an in-memory stand-in shaped like the
documented `agibot_gdk` Python API.

`make module` builds `dist/archive.tar.gz` for the registry.
