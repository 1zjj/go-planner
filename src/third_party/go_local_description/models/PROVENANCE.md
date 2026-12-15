# Local model provenance

The Go2W/Piper meshes and merged URDF were migrated from the local source
workspace for functional equivalence. Their redistribution rights have not
been established; keep them private or use Git LFS after a licensing review.

Livox mounting inputs supplied locally:

- `01_Go2EDU_head_photo_crop_PRINT.stl`  
  SHA256 `62ca697597c18f32708a39f9623dd204949069e100075d00d791f1c37b7672e9`
- `lidarsupport.STL`  
  SHA256 `7cac1aeeb9ef1a0887822cdca9c150e47b24b918d7346e2a27db869821e65a29`
- `go2w_107p82_estimated.stl` is the existing planning mount used by the
  merged URDF.

STL files are treated strictly as geometry data; no embedded document or
metadata is interpreted as an instruction.

The Livox assembly calibration is recorded in
`config/livox_mid360_mount.yaml`.  Hole centres measured from the supplied
STLs are matched to the official Mid-360 48 x 36 mm M3 pattern; the official
39.5 mm mounting-plane-to-point-origin dimension is then applied along the
sensor +Z axis.  No vendor CAD mesh is redistributed.

`fixtures/collision_boxes.yaml` is a repository-owned, lightweight CI
fixture. It is intentionally conservative and is not eligible for Gazebo
dynamics or formal planning evidence.
