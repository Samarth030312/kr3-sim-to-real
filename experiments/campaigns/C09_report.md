# C09 report - twin replay of the real session of 2026-11-09 (P4, L1 and L2)

Date 2026-12-16, branch sil-twin-l1 (b73aa8c). Six runs, all valid. Data: data/2026-12-16/C09_twin_vs_real.csv
(produced by experiments/campaigns/C09_analyze.sh); run dirs /data/kr3/runs/sil/2026-12-16/E9*.

## Question
Do the simulated levels behave like the real KR 3 R540 / KR C4 when they get the same commands?
L1 = Gazebo with the identified servo (p 32 1/s, tau 31.25 ms); L2 = RSI simulator with the identified
twin (6 cycles + 3 ms, C08). Each run replays one real session command for command (same script,
same seeds, same blocks).

| Run | Script | Real session bag |
|---|---|---|
| E901 / E902 | H01 axis sysid, 6 axes x 3 speeds | 2026-11-09-133415-470416 (session 1) |
| E911 / E912 | H03 pose sweep, 2 x 150 poses, seeds 1/2 | 2026-11-09-142157-f6ab71 (session 3) |
| E921 / E922 | H04 pose sweep, 2 x 100 poses, 18 deg, seeds 11/12 | 2026-11-09-150114-0de303 (session 4) |

## Method
1. `sysid_from_bag` on the sim bag: dead time D and lag T the level shows (median over joints).
2. `sysid_from_bag <real bag> --eval D T`: RMSE between the real arm's measured motion and what a plant
   with the level's D/T predicts from the real commands. Compared with the real arm's own best fit
   (the floor: no D/T model can do better) and the raw command-vs-measured RMSE.

## Result (max over the six joints, deg)

| Session | Raw (no model) | Floor (arm's own fit) | L1 servo model | L2 twin |
|---|---|---|---|---|
| 1 H01 | 0.0324 | 0.0017 | 0.0036 | **0.0017** |
| 3 H03 | 0.1243 | 0.0062 | 0.0121 | **0.0064** |
| 4 H04 | 0.1634 | 0.0047 | 0.0070 | **0.0049** |

- Every level shows the right total delay (~31-32 ms): L1 2 ms + 30 ms lag, L2 31 ms dead time.
- **L2 reproduces the arm at the floor** (within 0.0002 deg per joint on all three sessions, 0.001 deg on
  A1 in H03/H04): on these commands the twin is as good as any delay/lag model of the real arm.
- **L1 is 1.5-2x the floor.** The real KR C4 is pure dead time (31 ms, no lag); a Gazebo velocity loop
  can only produce a first-order lag, so it is right in total delay but wrong in shape. Fine for
  application behaviour and cycle times (errors stay < 0.013 deg); L2 stays the timing reference.
- All 302 + 202 replayed moves per level ended within 0.0000 deg of their target (PASS).

## Verdict
P4 (sim behaves like the arm) **met at L2**, met within 2x at L1. The L1 servo stays at 31.25 ms
(fitted total delay); a dead-time element in the Gazebo loop is not worth the complexity for now.

## Notes
- CPU peaked at 94 C during the L1 runs (package throttling counted); one simulation at a time held.
- Bags 141544 and 145204 carry no controller_state motion blocks (setup / checks), not used.
