# Third-party assets in this folder

| What | From | License |
|---|---|---|
| `g1_29dof.xml`, `meshes/` (decimated to ~8% of the triangles) | [unitreerobotics/unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco) `unitree_robots/g1` | BSD-3-Clause (`LICENSE-unitree_mujoco`) |
| `policies/walk` (FastSAC locomotion ONNX policy and its gains) | [amazon-far/holosoma](https://github.com/amazon-far/holosoma) `src/holosoma_inference/holosoma_inference/models/loco/g1_29dof` | Apache-2.0 (`LICENSE-holosoma`) |
| `policies/walk_unitree`, `policies/dance_102`, `policies/gangnam_style` (ONNX policies, motion CSVs, gains) | [unitreerobotics/unitree_rl_lab](https://github.com/unitreerobotics/unitree_rl_lab) `deploy/robots/g1_29dof/config` | Apache-2.0 (`LICENSE-unitree_rl_lab`) |
| `policies/waltz`, `policies/violin`, `policies/dance`, `policies/jump` (BeyondMimic motion-tracking ONNX policies, motion embedded in the model) | [HansZ8/RoboJuDo](https://github.com/HansZ8/RoboJuDo) `assets/models/g1/beyondmimic`; method: [BeyondMimic](https://github.com/HybridRobotics/whole_body_tracking) | CC BY 4.0 |

`policy.json` files were generated from each source's own deploy config: Unitree's
`deploy.yaml`, holosoma's inference config and ONNX metadata, or the metadata stored inside the BeyondMimic ONNX files.
