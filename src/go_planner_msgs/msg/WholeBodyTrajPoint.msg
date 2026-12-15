# One synchronized base/arm sample. hz is support-surface elevation in world;
# candidate-preview messages are not certified and must never be executed.
float64 x
float64 y
float64 yaw
float64 hz
float64[6] q
float64 vx
float64 vy
float64 wz
float64 dhz
float64[6] dq
# Optional cumulative time from trajectory header.stamp (seconds).
# Zero means legacy uniform WholeBodyTraj.dt spacing.
float64 time_from_start
