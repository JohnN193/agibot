# Genie Sim G2 robot description

`G2_NO_GRIPPER.urdf` is an unmodified copy of
[`source/agent2act/examples/urdf/G2_NO_GRIPPER.urdf`](https://github.com/AgibotTech/genie_sim/blob/4b0790ead644863c380e7b9e2c1ea25b2a57087e/source/agent2act/examples/urdf/G2_NO_GRIPPER.urdf)
from [AgibotTech/genie_sim](https://github.com/AgibotTech/genie_sim) at commit
`4b0790ead644863c380e7b9e2c1ea25b2a57087e`, licensed under the Mozilla Public License 2.0
(`LICENSE-MPL-2.0.txt`).

The per-chain kinematics in `src/agibot_g2/urdf/` are generated from it by
`tools/extract_chain.py` (joint names, origins, axes and limits only; no meshes).
Genie Sim notes that different G2 hardware revisions can have different joint
coordinates, so check these against your robot before relying on them for motion planning.
