# Livox Mid-360 head mount

`lidar_link` is the Livox point-cloud origin.  In the assembled pose its +X
axis points 45 degrees forward/down, +Y points left, and +Z points 45 degrees
forward/up.  The resulting transform from the Go2W `base` frame is:

```text
T = [0.31143572, 0.0, 0.05993187] m
R = [ 0.70710678, 0,  0.70710678,
      0,          1,  0,
     -0.70710678, 0,  0.70710678 ]
```

Derivation:

- The adapter's four outer holes and the support's side holes form the same
  75 x 20 mm rectangle.
- The support's diagonal face has a 48 x 36 mm rectangle, matching the four
  official M3 Mid-360 mounting holes.
- The official Mid-360 drawing places point-cloud origin `O` 39.5 mm above
  the bottom mounting surface.
- `01_Go2EDU_head_photo_crop_PRINT.stl` is centred on the existing
  `Head_upper` envelope with its rounded end forward.  Of the two symmetric
  support orientations, the selected one puts the sensor +X axis forward and
  down as installed.

The numeric source of truth is
`config/livox_mid360_mount.yaml`.  URDF, the raw-sensor simulator and
FAST-LIO2 are regression-tested against it.  The vendor visual mesh is not
redistributed; URDF uses the official 73 x 65 x 60 mm envelope.

Official reference: [Livox Mid-360 User Manual](https://terra-1-g.djicdn.com/851d20f7b9f64838a34cd02351370894/Livox/Livox_Mid-360_User_Manual_EN.pdf),
dimensions section and Appendix 1 (2024).

`task15_fastlio_mid360.yaml` intentionally receives a simulated IMU whose
frame is `base`, so its FAST-LIO `extrinsic_T/R` equals the physical
`base -> lidar_link` transform above.  On real hardware, if `/livox/imu` is
the Mid-360's internal IMU instead of a body-frame IMU, use Livox's internal
IMU-to-optical calibration (the upstream FAST-LIO `mid360.yaml`) and retain
this mount only as the robot's `base -> lidar_link` TF.  Mixing those two IMU
frame assumptions produces a double-applied 45 degree rotation.
