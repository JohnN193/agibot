# Model viam:agibot:g2-lidar

A Viam `camera` that serves point clouds from one of the G2's lidars, through `agibot_gdk.Lidar`.
`get_point_cloud` returns a binary PCD with `x y z` in meters (and `intensity` when the lidar reports
it), in the lidar's own frame. Points with NaN coordinates are dropped.

On a real G2 the front and back lidars each return about 20,000 points per scan, with fields
`x y z reflectivity tag timestamp`; only `x y z` are kept in the PCD.

## Frames

Both lidars are Livox Mid-360s on top of the chassis. Their poses relative to `base_link` (the
`base` component's frame) are in `/data/parameters/sensor/extrinsic_base_T_chassis_{front,back}_lidar.json`
on the robot; `struct_...` holds the CAD values. Each is tilted 10° down toward its own front.
`g2_fragment_example.json` uses G2-Genie's calibration:

| Component | Parent | Translation (mm) | Orientation |
|-----------|--------|------------------|-------------|
| `lidar-front` | `base` | 167.2, 209.5, 328.6 (front left) | faces forward, pitched 10° down |
| `lidar-back` | `base` | -242.2, -201.4, 328.2 (back right) | faces backward (180° yaw), pitched 10° down |

## Configuration

```json
{
  "lidar": "front"
}
```

| Name         | Type   | Inclusion | Description |
|--------------|--------|-----------|-------------|
| `lidar`      | string | Optional  | `front` (default), `back` or `chest`. The GDK on our test G2 has no chest lidar (`kLidarChest` is missing), so only `front` and `back` work there. |
| `timeout_ms` | float  | Optional  | How long to wait for a scan (default `1000`). |
| `image_size_px` | int | Optional | Size of the top-down image in pixels (default `640`); the panorama is as wide and a quarter as tall. |
| `image_range_m` | float | Optional | Meters from the lidar to the edge of the top-down image (default `10`). |

## DoCommand

| Command | Description |
|---------|-------------|
| `info`  | Size, point step, field names and timestamp of the latest scan. |

## Images

`GetImages` returns two JPEG projections of the latest scan, so the lidar shows in the Viam app's camera card:

| Source name | What it shows |
|-------------|---------------|
| `<lidar>-top` (e.g. `front-top`) | Bird's-eye view centered on the lidar (white cross). Forward is up, left is left, color is height (blue low, red high). Covers `image_range_m` in every direction. |
| `<lidar>-panorama` (e.g. `front-panorama`) | Spherical range image: azimuth across (forward in the middle, behind at both edges), elevation up, color is distance (red near, blue far). |

Pass `filter_source_names` to get just one.

