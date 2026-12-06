# Model viam:agibot:g2-camera

Viam `camera` for one of the G2's physical cameras, through `agibot_gdk.Camera`. Configure one
component per camera.

On the G2 we tested (GDK on G2-Genie, omnipicker grippers), these GDK streams deliver frames:

| Physical camera | `camera` | Streams | Size |
|-----------------|----------|---------|------|
| Head RGB-D (RealSense) | `head` | `head_color` (JPEG), `head_depth` (16-bit mm, `RS2_FORMAT_Z16`) | 640×400 each |
| Head stereo pair | `head_stereo` | `head_stereo_left`, `head_stereo_right` (JPEG, color only) | 1920×1536 each |
| Left gripper | `hand_left` | color | 1280×1056 |
| Right gripper | `hand_right` | color | 1280×1056 |

The fisheye, hand depth and upper/lower hand streams return no frames there. The `probe` command
lists what your robot delivers.

`get_images` returns every stream of the camera (filter with `filter_source_names`): JPEG for color
(JPEG and PNG from the robot pass through unchanged) and Viam raw depth (`image/vnd.viam.dep`,
millimeters) for depth. The GDK stamps frames with a monotonic clock, so images carry no capture time.

`get_point_cloud` works for cameras with depth (`head`, or any single `*_depth` stream): a binary PCD in
meters in the depth camera's optical frame (x right, y down, z forward), built from the depth image
and the GDK's intrinsics. For `head`, each point takes the color of the pixel it projects to in
`head_color`, treating the RealSense's color and depth sensors as co-located (they are about 15 mm
apart, so colors can be slightly off at object edges).

## Frames

Neither the GDK nor the Genie Sim URDFs give the camera mounts, so the frames in
`g2_fragment_example.json` were measured on G2-Genie (Dec 2026): the head RGB-D camera's height and
tilt from the floor plane in its own depth cloud, its forward offset from the arms in that cloud,
and the stereo and gripper cameras by fitting the corners of a chessboard that the head depth
camera had located. Expect errors of a few centimeters and a degree or two.

| Component | Parent | Translation (mm) | Points |
|-----------|--------|------------------|--------|
| `camera-forehead` (`head`) | `head` | 63, 0, 108 | forward, 26° down from the head's x axis |
| `camera-mouth` (`head_stereo`, left camera) | `head` | 47, -7, -57 | forward, 15° down from the head's x axis |
| `camera-left-hand` / `camera-right-hand` | `arm-left` / `arm-right` | 80, ±15, 55 | along the gripper, 43° toward the arm's -x (down when the cameras are upright) |

## Configuration

```json
{
  "camera": "head"
}
```

| Name           | Type   | Inclusion | Description |
|----------------|--------|-----------|-------------|
| `camera`       | string | Optional  | `head` (default, color + depth) or `head_stereo` (left + right), or one stream: `head_color`, `head_depth`, `head_stereo_left`, `head_stereo_right`, `head_back_fisheye` (`head_center_fisheye` on older GDKs), `head_left_fisheye`, `head_right_fisheye`, `hand_left`, `hand_right`, `hand_left_depth`, `hand_right_depth`, and on robots that have them `hand_{left,right}_{upper,lower}` and `hand_{left,right}_{upper,lower}_depth`. Names ending in `depth` are depth streams. |
| `timeout_ms`   | float  | Optional  | How long to wait for a frame (default `1000`). |
| `jpeg_quality` | int    | Optional  | Quality for frames the module encodes (default `85`). |
| `pcd_stride`   | int    | Optional  | Use every Nth depth pixel in each direction for point clouds (default `2`, about 64,000 points). |
| `max_depth_m`  | float  | Optional  | Drop points farther than this (default `10`). |

## DoCommand

| Command   | Arguments    | Description |
|-----------|--------------|-------------|
| `info`    |              | Width, height, frame rate and intrinsics of each stream. |
| `latency` | `window_sec` | Maximum and average latency of the first stream over the window. |
| `frame_info` |            | Encoding, color format, bit depth, size and timestamp of each stream's latest frame, as the GDK reports them. |
| `probe`   | `timeout_ms` | Tries every camera stream the GDK knows and reports which deliver frames, with their format and intrinsics. |
