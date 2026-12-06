# Model viam:agibot:g2-movementsensor

Viam `movement_sensor` from a G2 IMU (`Imu.get_latest_imu`) and, if `odometry` is on, the chassis
odometry from AgiBot's SLAM (`Slam.get_odom_info`). Odometry is off by default: when the robot's SLAM
isn't running, every call logs `Slam odom is null` and returns nothing.

| Method                    | Source |
|---------------------------|--------|
| `get_orientation`         | Odometry pose (only with `odometry`) |
| `get_linear_velocity`     | Odometry twist (m/s, only with `odometry`) |
| `get_angular_velocity`    | IMU (deg/s) |
| `get_linear_acceleration` | IMU (m/s²) |
| `get_position`            | Not supported: odometry is local, not GPS. `get_readings` has `position_meters`. |

With `odometry`, `get_readings` also reports the odometry's stationary flag and localization confidence and state when
the GDK provides them.

## Configuration

```json
{
  "imu": "chassis"
}
```

| Name         | Type   | Inclusion | Description |
|--------------|--------|-----------|-------------|
| `imu`        | string | Optional  | `chassis` (default), `chest`, `front` or `back`. |
| `timeout_ms` | float  | Optional  | How long to wait for IMU data (default `1000`). |
| `odometry`   | bool   | Optional  | Use AgiBot's SLAM for pose and velocity (default `false`). Needs the robot's SLAM running. |

## DoCommand

| Command | Description |
|---------|-------------|
| `odom`  | The raw odometry message (only with `odometry`). |
| `imu`   | The raw IMU message. |
