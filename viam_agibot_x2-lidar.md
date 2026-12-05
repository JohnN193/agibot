# Model viam:agibot:x2-lidar

A Viam `camera` that serves the X2 Ultra's chest lidar (`/aima/hal/sensor/lidar_chest_front/lidar_pointcloud`,
10 Hz, frame `lidar_chest_front`) as PCD point clouds with x, y, z and intensity in meters.

## Configuration

```json
{}
```

| Name         | Type  | Inclusion | Description |
|--------------|-------|-----------|-------------|
| `timeout_ms` | float | Optional  | How long to wait for a point cloud (default `2000`). |

## DoCommand

`{"command": "info"}` returns the cloud's frame, size and fields.
