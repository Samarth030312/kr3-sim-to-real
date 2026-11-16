# Gripper: design, manufacture and integration (P7-P8)

Scope: a **pneumatic parallel gripper body bought from a vendor** (Festo DHPS / SMC MHZ2 class,
small bore) with **adapter plate and fingers designed and manufactured by us**. This follows
ADR-0003 and the roadmap's recommendation. Designing the actuator itself is out of scope.

> Status: design requirements and procedure. Dimensions marked **VERIFY** must be taken from
> the KR 3 R540 datasheet drawing and the chosen gripper's vendor drawing before machining.

## 1. Requirements (derived)

| Requirement | Value | Source |
|---|---|---|
| Rated payload incl. gripper + adapter + part | <= 2.0 kg at the rated load-centre distance | KR 3 R540 datasheet |
| Gripper + adapter + fingers mass | target <= 0.6 kg | payload budget (Fig. 13) |
| Heaviest part | <= 1.0 kg | payload budget |
| Grip force | >= 37 N for a 0.5 kg part (mu 0.2, a 5 m/s^2, S 2) | `ros2 run kr3_gripper_sim grip_force --mass 0.5` |
| Stroke | 50 mm total (sim default `stroke:=0.05`) | parallel_gripper.xacro |
| TCP | on the gripper axis, 110 mm from the flange (sim default) | parallel_gripper.xacro `tcp_z - 0.02` |
| Safe state on air loss | hold (spring/check valve) | roadmap Ch. 10 |

Re-run the sizing for your real parts and gripper before ordering:

```bash
ros2 run kr3_gripper_sim grip_force --mass 0.5 --mu 0.2 --accel 5 --safety 2 --gripper-mass 0.45
```

## 2. Adapter plate (robot flange -> gripper)

| Feature | Specification |
|---|---|
| Robot side | ISO 9409-1 bolt pattern of the KR 3 R540 flange: pitch circle, bolt count, thread and the dowel/fit diameter **VERIFY** from the KUKA datasheet drawing and measure the real flange (P0 inventory) |
| Orientation | 1 dowel pin (H7 hole) + 1 slotted hole to avoid over-constraint; mark the flange 0 deg reference |
| Gripper side | the vendor's mounting pattern (**VERIFY** vendor drawing) with its own centring feature |
| Material | aluminium 6061-T6 (or 6082), 8-10 mm thick, pocketed to save mass |
| Screws | counterbored, ISO 4762 class 8.8, thread-locker medium strength, torque per screw size |
| Cable/hose | exit slot aligned with A6 0 deg, strain relief, slack for A6 +-350 deg (A4 +-175 deg) |

Model it in Onshape (free EDU plan) or FreeCAD, export STEP for the workshop and STL for the
simulation. Keep the plate's origin on the flange centre with z along the flange normal so it
matches `tool0`.

## 3. Fingers

- Print PETG or PA12 first; fin-ray or V-groove profile; replaceable pads (TPU or rubber).
- Form-fit (V-groove) fingers cut the required grip force several-fold compared to flat pads.
- Finger length sets the TCP: every change updates `tcp_z` in the xacro **and** TOOL_DATA.

## 4. Getting the real gripper into the twin

1. Export the assembly (adapter + gripper + fingers) per link as STL in **metres**, origin at
   the joint axes. Check each file:
   ```bash
   ros2 run kr3_tools stl_info gripper_base.stl finger_left.stl finger_right.stl
   ```
   (sizes must be decimetres or less, never hundreds - that would be millimetres).
2. Replace the box geometry in `kr3_gripper_sim/urdf/parallel_gripper.xacro` with the meshes;
   set `mass`, `stroke`, `tcp_z` from the vendor datasheet and your CAD mass properties.
3. Regenerate the collision matrix and paste it into the SRDF:
   ```bash
   ros2 run kr3_tools compute_collision_matrix robot.urdf robot.srdf 100000
   ```
4. Run the full L0 suite (`scripts/test_all.sh`) - pick-and-place must stay at 100 %.
5. Mirror into the controller (lab owner present, before/after screenshots, changelog):
   TOOL_DATA[n] = gripper_tcp pose relative to the flange (convert with
   `kr3_common::matrix_to_kuka_frame`), LOAD_DATA[n] = total mass, centre of mass, inertia.
6. P8: bench test the gripper alone, mount, verify the TCP with the 4-point method on the
   smartPAD, compare with the URDF TCP (< 1 mm), then swap the virtual gripper backend for the
   real one (`gripper_<name>.launch.xml`) - the application code does not change.
