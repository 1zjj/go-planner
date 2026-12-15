# Vendored FAST-LIO2

This directory is sourced from the official `hku-mars/FAST_LIO` repository at
commit `7cc4175de6f8ba2edf34bab02a42195b141027e9`.

The local `livox_ros_driver` package is message-only. It exists so the official
FAST-LIO2 Livox `CustomMsg` input can be exercised by deterministic simulation;
it does not pretend to be a hardware driver. Real MID-360S operation must use
Livox ROS Driver 2 and a separately validated driver/FAST-LIO compatibility
layer.
