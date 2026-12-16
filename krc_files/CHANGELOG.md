# Controller change log

| Date | File / data | Change | Approved by | Commit |
|---|---|---|---|---|
| _P0_ | (inventory) | Read-only copy of current RSI files - no change | _lab owner_ | |
| 2026-11-08 | archive (kept privately) | Controller archive (File > Archive > All, 310 files) taken by the lab owner; key files copied here, full zip in `/data/kr3/runs/real/calibration/2026-11-08/` (sha256 348014fd...f001). Read only, nothing changed on the controller | lab owner | this PR |
| 2026-11-09 | `kr3_rsi/` | Prepared, **not yet deployed**: RSI context, Ethernet config and KRL program for the ROS 2 driver (see `kr3_rsi/README.md`) | pending: lab owner on deployment | this PR |
| 2026-11-09 | `kr3_p1/` | Prepared, **not yet deployed**: KRL program with 19 exact PTP poses for the P1 kinematics check (see `kr3_p1/README.md`) | pending: lab owner on deployment | this PR |
| 2026-11-09 | `kr3_rsi20/` | **Deployed** (envelope stage 2): copy of `kr3_rsi` with AXISCORR +-20 deg, AXISCORRMON 21 deg, start position HOME; used for H01-H04 and C07 in AUT behind the cell safeguard | lab owner | bdde998 |
| 2026-12-16 | `kr3_rsi60/` | Prepared, **not yet deployed** (envelope stage 3): AXISCORR +-60 deg, AXISCORRMON 61 deg, start position CELL_CENTER {A1 -20, A2 -52, A3 95, A4 -9, A5 47, A6 -15} = middle of every application's joint range (all five within 43 deg, `docs/envelope_stage3.md`). Deploy after the C10 dress rehearsal at L2 and the real-cell clearance check | pending: lab owner on deployment | this PR |
