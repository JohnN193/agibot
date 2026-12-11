# Model viam:agibot:x2-leg-odometry

A Viam `movement_sensor` for the X2's leg odometry, `/aima/mc/leg_odometry` (about 170 Hz). Motion
control works out from the leg joints how fast the pelvis is moving and turning, and this model
reports it as linear velocity, angular velocity and orientation. It reads zero when the robot stands
still, which an IMU cannot tell you.

A SLAM or navigation service can use it the way it would use wheel odometry on a rover: as an
estimate of how far the robot travelled between two scans.

| Reading | From the message | Units |
|---------|------------------|-------|
| `GetLinearVelocity`  | `twist.twist.linear`    | m/s |
| `GetAngularVelocity` | `twist.twist.angular`   | degrees/s |
| `GetOrientation`     | `pose.pose.orientation` | orientation vector |

The message gives the twist for its child frame, `base_link`, which is the pelvis with +X forward.
The orientation is that of `base_link` in `leg_odom`, a frame that starts where motion control did,
so its heading means nothing to a map. `GetPosition` and `GetLinearAcceleration` are not supported.

## Configuration

No attributes.

```json
{}
```

Give the component a frame at the pelvis, facing the way `base_link` does, so a consumer can turn
the velocity into its own frame.

## DoCommand

`{"command": "odometry"}` returns the latest raw message, with the pose in `leg_odom`.
