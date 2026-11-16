# kr3_learning (parallel track, starts in P5) - C/C++ only

Placeholder on purpose (roadmap Ch. 11: P0-P4 are integration-bound, not compute-bound).
It enters once (a) the twin is validated in P4 and (b) there is a question that needs
thousands of simulations: a reaching / pick policy, gripper-finger design sweeps, domain
randomisation. Plan (no Python, per project rules):

- Simulation: **MuJoCo C API** (`mujoco.h`, native C) with the model generated from the same
  URDF; thousands of environments stepped in parallel with a C++ thread pool (one `mjData`
  per thread, shared `mjModel`) - or MJX/Isaac only if a C++ API path exists.
- Learning: PPO in C++ with **LibTorch** (PyTorch C++ API, CUDA on the HPC GPU nodes).
- Export: ONNX, executed on the cell side with **ONNX Runtime C++** inside an rclcpp node.
- `hpc/`: SLURM array + Apptainer definition run the C++ trainer binary `kr3_learning_train`.
- Validation path: policy.onnx -> L1 replay -> L3 shadow mode -> only then commanded motion.

`COLCON_IGNORE` keeps it out of the ROS build until it has code.
