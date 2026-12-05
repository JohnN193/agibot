# AgiBot X2 robot description

Unmodified copies of two URDFs from [AgibotTech/agibot_x2_urdf](https://github.com/AgibotTech/agibot_x2_urdf)
at commit `575cc6b988f976c23550e0db85aa1e5475d3652d`, licensed under the Mulan Permissive Software
License v2 (`LICENSE-MulanPSL-2.0.txt`):

- `v1.3.0/x2_ultra.urdf`: X2 Ultra (nameplate ends in "X2 Ultra")
- `v1.4.0/X2-Ultra.urdf`: X2 Ultra (new version, nameplate ends in "X2 Ultra -N"); the X2 EDU has the
  same body and arms without the head

The per-chain kinematics in `src/agibot_x2/urdf/` are generated from them by `make x2-kinematics`
(joint names, origins, axes and limits only; no meshes).
