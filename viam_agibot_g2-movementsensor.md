# Model viam:agibot:g2-movementsensor

Viam `movement_sensor` from the G2's chassis odometry (`Slam.get_odom_info`) and an IMU
(`Imu.get_latest_imu`).

| Method                    | Source |
|---------------------------|--------|
| `get_orientation`         | Odometry pose |
| `get_linear_velocity`     | Odometry twist (m/s) |
| `get_angular_velocity`    | IMU (deg/s) |
| `get_linear_acceleration` | IMU (m/s²) |
| `get_position`            | Not supported: odometry is local, not GPS. `get_readings` has `position_meters`. |

`get_readings` also reports the odometry's stationary flag and localization confidence and state when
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

## DoCommand

| Command | Description |
|---------|-------------|
| `odom`  | The raw odometry message. |
| `imu`   | The raw IMU message. |
