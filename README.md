# hobot_stereonet_utils

A binocular auxiliary package that provides a single image-capture node for collecting
images from a stereo camera or depth stream.

## Description

`save_stereo_img` subscribes to a `sensor_msgs/msg/Image` topic and saves the latest
frame to disk whenever you press `Enter`. It auto-detects the image encoding from the
incoming message, so the same binary works for both color and depth streams.

Supported encodings:

| Encoding | Description                           |
| -------- | ------------------------------------- |
| `nv12`   | YUV420 (NV12) color, converted to BGR |
| `rgb8`   | 8-bit RGB, converted to BGR           |
| `bgr8`   | 8-bit BGR, saved as-is                |
| `bgra8`  | 8-bit BGRA, converted to BGR          |
| `rgba8`  | 8-bit RGBA, converted to BGR          |
| `mono8`  | 8-bit grayscale                       |
| `mono16` | 16-bit grayscale / depth              |

Color images are saved as 8-bit BGR PNG; `mono16` depth is saved as a 16-bit PNG.

## Compilation

```shell
# Cross-compilation for X5
bash ./robot_dev_config/build.sh -p X5 -s hobot_stereonet_utils
```

## Running

Start the publisher that outputs the image topic you want to capture, then run:

```shell
# Capture stereo (combined) images
ros2 run hobot_stereonet_utils save_stereo_img --ros-args \
  -p sub_topic:=/husq_stereo_cam_node/image_combine_rgb \
  -p dir:=/userdata/saved/stereo_imgs \
  -p prefix:=combine

# Capture depth images
ros2 run hobot_stereonet_utils save_stereo_img --ros-args \
  -p sub_topic:=/StereoNetNode/stereonet_depth \
  -p dir:=/userdata/saved/depth_imgs \
  -p prefix:=depth
```

Press `Enter` to save one frame. The file is written as
`<dir>/<prefix>_<NNN>.png`, where `<NNN>` is an auto-incrementing sequence number.

### Running Parameters

| Name        | Default              | Description                      |
| ----------- | -------------------- | -------------------------------- |
| `sub_topic` | `/image_combine_raw` | Image topic to subscribe to      |
| `dir`       | `./data/calib_imgs`  | Directory where images are saved |
| `save_num`  | `1`                  | Starting sequence number         |
| `prefix`    | `img`                | Filename prefix                  |

## Usage Scenarios

### Capture Checkerboard Images for Stereo Calibration

Use the saved images with the
[stereo calibration repository](https://github.com/D-Robotics/stereo_calib.git) to
calibrate a stereo camera.
