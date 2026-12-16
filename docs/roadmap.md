# Roadmap: phases and exit gates (Nov 2026 - Apr 2027)

Source: *KUKA KR3 R540 Simulation-First Platform Roadmap v1.0*. Rule: a phase that touches
the real arm never starts before its simulation twin has passed its gate. Stretch windows if
hours drop; never skip gates.

```mermaid
gantt
    title KR3 R540 Simulation-First Platform Roadmap
    dateFormat  YYYY-MM-DD
    axisFormat  %d %b
    section Foundation
    P0 Ubuntu + network + safety baseline   :p0, 2026-11-02, 10d
    P1 Model truth - URDF and FK validation :p1, 2026-11-09, 18d
    section Simulation (SIL)
    P2 SIL core - mock HW, MoveIt, Gazebo    :p2, 2026-11-16, 24d
    P3 Teleop hardening on real arm          :p3, 2026-11-23, 21d
    P4 Digital twin fidelity and system ID   :p4, 2026-12-07, 28d
    section End-effector (virtual)
    P5 Virtual gripper and pick-place in sim :p5, 2026-12-21, 35d
    P6 HIL - controller in the loop          :p6, 2027-01-11, 28d
    section Hardware
    P7 Gripper selection, flange, I/O prep   :p7, 2027-01-18, 25d
    G  Gripper arrives (estimate)            :milestone, g, 2027-02-01, 0d
    P8 Gripper integration sim-to-real       :p8, 2027-02-01, 28d
    section Platform
    P9 Platform, docs, HMI, RAG, handover    :p9, 2027-02-15, 40d
    HPC learning track (parallel)            :hpc, 2027-01-04, 75d
```

## Status of this repository (what the code already covers)

| Phase | Gate | Repo support | Still needs |
|---|---|---|---|
| P0 | kuka-net-check passes after cold boot; driver connects read-only; KSS/RSI versions written down | `ros2 run kr3_tools kuka_net_check`, `docs/runbooks/network_setup.md`, `docs/templates/inventory.md`, `docs/templates/safety_sop.md`, `krc_files/` | the lab: run it, fill the inventory, sign the SOP |
| P1 | FK error < 1 mm / < 0.1 deg over >= 15 poses, plot committed | `kr3_description` (datasheet kinematics, tested), `ros2 run kr3_tools fk_validate`, `kr3_tools/examples/poses_template.csv` | 15-20 real smartPAD readings; real meshes |
| P2 | fresh clone builds in CI; same teleop launch at L0/L1/L2 with only `mode` changed | **Done**: `mode:=mock`, `mode:=gz` (Gazebo Fortress, physical cell, ADR-0006/0007), `mode:=rsisim` (own RSI driver + C simulator); MoveIt (OMPL+Pilz), Servo teleop; supervisor gate + watchdog tested on L0, L1, L2; CI with sanitizers and static analysis; campaign C01 (every application on all three levels); Servo teleop tested at L0, L1 and L2 (`test_l[012]_teleop_servo`) | - |
| P3 | p99 jitter < 1 ms over 10 min; 0 unexplained RSI stops in 5 sessions; failure modes documented | `kr3_supervisor` (modes, watchdog, gate - tested), `kuka_cli record`, `jitter_from_bag`, runbooks; pre-check on the cell PC passed (C04 E550: L2 loop p99 4.26 ms = 0.26 ms jitter over 10 min, stock kernel); failure modes injected at L0-L2 (C03, C04); `docs/runbooks/l3_bringup.md` | sessions on the real arm |
| P4 | per-joint tracking RMSE known; corrected L1 sim < 0.2 deg RMS on held-out trajectories | `twin_metrics`, `command_to_motion_lag`, experiment DB, `kr3_cell` scene | excitation runs on the arm, measured cell |
| P5 | >= 95 % over 200 randomized sim trials at L1; gripper chosen with justification | **Simulation gate passed**: 200/200 randomized picks at L1 (C01 E210, `experiments/campaigns/C01_report.md`); `kr3_gripper_sim`, `kr3_pick_place` + trial runner, `grip_force` | `gripper_selection.md` (needs the lab: budget, flange, I/O) |
| P6 | 100 consecutive ghost picks at T1, no RSI faults, TCP within +-1 mm | same app with `mode:=real` | the arm |
| P7-P8 | design review signed; 100 real picks >= 95 % | gripper xacro is parametric; GripperCommand backend swap point | hardware |
| P9 | a new student finishes the sim exercise in one day using only the docs | Docker image, labs, runbooks | web HMI, RAG assistant, handover video |

## Phase gates (tick only with evidence committed)

- [ ] **P0** kuka-net-check PASS after cold boot (10x over 2 reboots); read-only driver connection; KSS + RSI versions in `inventory.md`; SOP signed
- [x] **P1** `fk_validate` PASS on >= 15 real poses; `fk_validation.csv` + plot committed; `frames.md` reviewed: 20 poses, 0.009 mm / 0.0084 deg (2026-11-09, `krc_files/kr3_p1/fk_validation_2026-11-09.csv`, `docs/figures/P1_fk_errors.svg`, `docs/frames.md`)
- [x] **P2 (L0 part)** fresh build + all L0 tests green (`scripts/test_all.sh`)
- [x] **P2 (L2)** same launch with `mode:=rsisim` (end-to-end test with fault injection)
- [x] **P2 (L1)** same launch with `mode:=gz`: C01 15/15 valid on L0/L1/L2 (`experiments/campaigns/C01_report.md`), `test_l1_supervisor_gate` 7/7
- [ ] **P3** latency report: p99 jitter < 1 ms (10 min); 5 sessions with 0 unexplained stops; failure-mode tests documented - pre-checks: C04 E550 p99 0.26 ms, C10 E1050 p99 0.36 ms with the twin; faults rehearsed at 0.5 rad/s (C10); open: 5 sessions on the arm
- [x] **P4** RMSE per joint before/after model correction, on held-out real sessions: L2 twin `experiments/campaigns/C08_twin_identification.md` (0.0008-0.0071 deg, before 0.027-0.142 deg) and C09 (`experiments/campaigns/C09_report.md`, 2026-12-16): the real sessions replayed at L1 and L2, L2 at the fit floor (max 0.0064 vs 0.0062 deg), L1 servo 31.25 ms max 0.0121 deg (criterion < 0.2 deg RMS)
- [x] **P5 (simulation)** 200 randomized trials at L1 >= 95 %: 200/200 (C01 E210_pick200_L1, seed 210)
- [ ] **P5 (gripper)** `gripper_selection.md`
- [ ] **P6** (started 2026-11-09: shadow, first motion, fault stops on steel, automatic-mode RSI campaigns) 100 ghost picks at T1, TCP +-1 mm, recorded bags + `hil_report.md` (data, no video)
- [ ] **P7** design review signed, parts on bench, sim uses real gripper model
- [ ] **P8** 100 real picks >= 95 %, `sim_vs_real.md`
- [ ] **P9** v1.0 tag, docs site, lab handouts, handover video
