# Model viam:agibot:g2-lidar

A Viam `camera` that serves point clouds from one of the G2's lidars, through `agibot_gdk.Lidar`.
`get_point_cloud` returns a binary PCD with `x y z` in meters (and `intensity` when the lidar reports
it), in the lidar's own frame. Points with NaN coordinates are dropped.

## Configuration

```json
{
  "lidar": "front"
}
```

| Name         | Type   | Inclusion | Description |
|--------------|--------|-----------|-------------|
| `lidar`      | string | Optional  | `front` (default), `back` or `chest`. |
| `timeout_ms` | float  | Optional  | How long to wait for a scan (default `1000`). |

## DoCommand

| Command | Description |
|---------|-------------|
| `info`  | Size, point step, field names and timestamp of the latest scan. |
