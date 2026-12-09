# P1a local depth input

Ground robots launched with exploration architecture `v2` and simulation time
consume their depth camera alongside lidar. Hardware depth input remains disabled
pending qualification. Aerial and legacy planners are unchanged.

The local node accepts `depth.enabled` (default `false`) and
`depth.frame_convention` (`optical` by default, or `body`). The simulation launch
sets `depth.enabled: true` and `depth.frame_convention: body`, matching the
simulator camera TF: forward, left, up. Optical frames use right, down, forward.
Do not change the convention without checking the camera TF.

Inputs are `/<robot>/camera/depth_image` and
`/<robot>/camera/camera_info`. Images must be rectified `32FC1` metres with
matching calibration frame and dimensions. The node samples every fourth pixel,
retains finite ranges from 0.05 through 8 metres, and processes at most one image
per 0.5 seconds of capture time. Missing, zero, nonfinite and out-of-range returns
produce no clearing rays. Projection uses the camera origin and TF at the image
stamp; missing odometry, calibration or capture-time TF prevents insertion.

## Recording and replay

The node publishes each inserted image on
`/<robot>/mgg/local_planner/depth_image_used`, preserving its original stamp,
frame and bytes. This reliable, volatile topic is the bounded replay input;
start the recorder before the trial. The recorder also retains the simulator's
small, static `camera/camera_info` calibration stream, lidar, odometry and stamped
TF. Do not independently sample raw depth images: that can select different
images from the live planner and creates unnecessarily large bags.

The local replay consumes `depth_image_used` without another rate filter and
uses the same projection and capture-time TF conversion as the live node.
Recording only raw `camera/depth_image` does not supply this replay input.
Calibration changes during a trial are outside the current simulation contract;
qualifying hardware requires its calibration and frame conventions separately.
