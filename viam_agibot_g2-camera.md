# Model viam:agibot:g2-camera

Viam `camera` for one of the G2's cameras, through `agibot_gdk.Camera`. Configure one component per
camera.

`get_images` returns JPEG for color and grayscale cameras (JPEG and PNG from the robot pass through
unchanged) and Viam raw depth (`image/vnd.viam.dep`, millimeters) for `head_depth`. The image's capture
time is the robot's timestamp.

## Configuration

```json
{
  "camera": "head_color"
}
```

| Name           | Type   | Inclusion | Description |
|----------------|--------|-----------|-------------|
| `camera`       | string | Optional  | One of `head_color` (default), `head_depth`, `head_stereo_left`, `head_stereo_right`, `head_back_fisheye` (`head_center_fisheye` on older GDKs), `head_left_fisheye`, `head_right_fisheye`, `hand_left`, `hand_right`, `hand_left_depth`, `hand_right_depth`, and on robots that have them `hand_{left,right}_{upper,lower}` and `hand_{left,right}_{upper,lower}_depth`. Names ending in `depth` are depth cameras. |
| `timeout_ms`   | float  | Optional  | How long to wait for a frame (default `1000`). |
| `jpeg_quality` | int    | Optional  | Quality for frames the module encodes (default `85`). |

## DoCommand

| Command   | Arguments    | Description |
|-----------|--------------|-------------|
| `info`    |              | Width, height and frame rate. |
| `latency` | `window_sec` | Maximum and average latency over the window. |
| `frame_info` |            | Encoding, color format, bit depth, size and timestamp of the latest frame, as the GDK reports them. |
