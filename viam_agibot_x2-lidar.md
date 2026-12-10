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
| `image_size_px` | int | Optional | Size of the top-down image in pixels (default `640`); the panorama is as wide and a quarter as tall. |
| `image_range_m` | float | Optional | Meters from the lidar to the edge of the top-down image (default `10`). |
| `point_times` | bool | Optional | Add a `time` field to the PCD: the seconds from the scan's first point to each point, with the points sorted by it (default `false`). A scan takes about 95 ms to sweep, so a consumer that corrects for the lidar's own motion needs this. |

## DoCommand

`{"command": "info"}` returns the cloud's frame, size and fields.

## Images

`GetImages` returns two JPEG projections of the latest scan, so the lidar shows in the Viam app's camera card:

| Source name | What it shows |
|-------------|---------------|
| `<lidar>-top` (e.g. `chest-top`) | Bird's-eye view centered on the lidar (white cross). Forward is up, left is left, color is height (blue low, red high). Covers `image_range_m` in every direction. |
| `<lidar>-panorama` (e.g. `chest-panorama`) | Spherical range image: azimuth across (forward in the middle, behind at both edges), elevation up, color is distance (red near, blue far). |

Pass `filter_source_names` to get just one.

