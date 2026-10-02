# Adapter test data

- `r7_gate_crop.json.gz`: run drone-r7, robot_4 at the SubT hangar gate
  (lane drone-door). Its own lidar returns from the archived mapping
  keyframes up to sim 82 s (returns nearer than 0.45 m to their capture sensor origin
  dropped, as `lidar_min_range` does), cropped to 2.5 m horizontally and
  ±1.2 m vertically of its hover at world (−10.306, 0.945, 1.769), with
  each keyframe's sensor origin; its flown trajectory from sim 76 to 83.5 s
  (`trajectory.csv`, ground truth, which is its odometry in simulation);
  all in `robot_4/odom`. Made by
  `/tmp/swarmdeck-lanes/drone-door/r7-crop/make_r7_crop.py` from the run's
  `peer_maps` archive; the source digests are in the file.

The r1 fixture decodes SDRGB1 as its 16-byte header, planar XYZ float32s,
then planar RGBA bytes, validating chunk hashes/counts/lengths. Each origin
is transformed by the full capture pose, including the lidar mount. There
is no traversed-space carve. These sparse archived keyframes are not a
full-rate dump of the live adapter or EGO occupancy map.
