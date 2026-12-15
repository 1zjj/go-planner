# Scenario sources

Each `taskXX_*` directory is an independent schema-v4 scenario:

- `scene.yaml`: invariant geometry, payload, start/goal, and task semantics.
- `difficulties.yaml`: easy/normal/hard overrides.
- `expected.yaml`: assertions and eligibility rules, never planner hints.
- `gazebo/` and `rviz/`: optional generated presentation assets.

The online planner never reads these YAML obstacle boxes in
`sim_lidar_gt_odom` or `sim_fastlio`. They generate the Gazebo world and RViz
display; occupancy is learned through `/cloud_registered`. Only the explicitly
named `static_oracle` test profile injects scenario truth into a map.
