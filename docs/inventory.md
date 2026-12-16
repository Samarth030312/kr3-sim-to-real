# Cell inventory (gate P0)

What the controller runs and how the PC reaches it. Serial numbers and the controller MAC stay in the
private session notes, not here.

## Controller and robot

| Item | Value | Source |
|---|---|---|
| Robot | KUKA KR 3 R540 (KR 3 AGILUS), 6 axes, 3 kg | name plate, `kr3_description` |
| Controller | KR C4 compact | name plate |
| System software | KSS 8.3.31 | smartPAD *Help > Info*, 2026-11-09 |
| RobotSensorInterface | RSI 3.3.3 | smartPAD *Help > Info > Options*, 2026-11-09 |
| RSI cycle | 4 ms (IPO), measured 4.000 ms mean | session 1, `2026-11-09_L3_first_session.md` |
| KLI port | X66, RSI address 10.10.1.147/24, PC 10.10.1.101 | `docs/runbooks/l3_first_session.md` |
| Tool | TOOL_DATA[1] "HO1": X 36.7, Y 0.2, Z 32.4 mm (flange frame) | controller archive |
| Programs | `kr3_rsi` (5 deg), `kr3_rsi20` (20 deg), `kr3_rsi60` (60 deg, stage 3) | `krc_files/CHANGELOG.md` |

## Gate B after cold boot (P0 needs 10 PASS over at least 2 cold boots)

Run `scripts/lab_preflight.sh`, then `kuka_net_check` (6 checks) after the controller has booted
from cold. One row per run.

| # | Date | Boot | `kuka_net_check` | ping mean ms | Note |
|---|---|---|---|---|---|
| 1 | 2026-11-09 | 1 | 6/6 PASS | 0.15-0.30 | after the image fix (#31) |
| 2 | | | | | |
| 3 | | | | | |
| 4 | | | | | |
| 5 | | | | | |
| 6 | | | | | |
| 7 | | | | | |
| 8 | | | | | |
| 9 | | | | | |
| 10 | | | | | |

Missing for P0: rows 2-10 and the signed SOP. On a lab day each block start is a fresh link, so
repeat the check at the start, before the archive, and at the end (3 rows per day, after cold boot
only for the first one).
