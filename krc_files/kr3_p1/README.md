# kr3_p1 - gate D / P1 kinematics check program (prepared 2026-11-09, not yet deployed)

`kr3_p1_poses.src` drives the arm PTP to 19 poses and HALTs at each one, so the axis values are
exactly the programmed ones (on 2026-11-08 the poses were jogged by hand and the CSV holds the
jog-table guide angles, not the displayed values; pose 5 differed by 0.37 deg in orientation).

- Poses 4-10 and 12-16: the twelve poses of 2026-11-08, now at exact angles.
- Poses 1-3, 11, 17-19: new, chosen to cover what the twelve did not: A1 beyond +-90 deg, A2 forward
  of -75 deg (-55, -60), A2 back to -120 deg with A3 140 deg, A5 down to -100 deg, A4 +-150 deg.
- Every pose: flange >= 330 mm above the base plane in the URDF model, A4 within +-150 deg, A6
  within +-180 deg (a pen may be mounted), 10 % axis speed, sorted by A1 so moves stay short.

Use: copy to `KRC:\R1\Program`, select, T1, program override 10 %, hold enabling + Start. At each
HALT read *Display > Actual position > Cartesian* (tool 0, base 0) into `p1_poses_to_fill.csv`,
then on the PC:

```bash
ros2 run kr3_tools fk_validate p1_poses_to_fill.csv --out fk_validation.csv
```

Pass: >= 15 poses, < 1 mm, < 0.1 deg (exit code 0).
