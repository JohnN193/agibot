# Genie Sim G2 robot description

`G2_crsB_omnipicker.urdf` is an unmodified copy of
[`source/data_collection/config/robot_cfg/G2/G2_crsB_omnipicker.urdf`](https://github.com/AgibotTech/genie_sim/blob/4b0790ead644863c380e7b9e2c1ea25b2a57087e/source/data_collection/config/robot_cfg/G2/G2_crsB_omnipicker.urdf)
from [AgibotTech/genie_sim](https://github.com/AgibotTech/genie_sim) at commit
`4b0790ead644863c380e7b9e2c1ea25b2a57087e`, licensed under the Mozilla Public License 2.0
(`LICENSE-MPL-2.0.txt`).

The per-chain kinematics in `src/agibot_g2/urdf/` are generated from it by
`tools/extract_chain.py` (joint names, origins, axes and limits, plus collision boxes from
`tools/g2_geometry.json`; no meshes). It matches a G2 with omnipicker grippers; Genie Sim notes that
other G2 hardware revisions can have different joint coordinates, so check these against your robot
before relying on them for motion planning.
