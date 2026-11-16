# krc_files/ - every file deployed to the KR C4, versioned (principle P7)

Copy (never edit in place) the controller-side files that make the driver work, then commit:

| File | Where it lives on the controller | Purpose |
|---|---|---|
| `ros_rsi_ethernet.xml` (name per your setup) | `C:\KRC\ROBOTER\Config\User\Common\SensorInterface\` | RSI Ethernet config: client IP **172.31.1.101**, port **59152** |
| `ros_rsi.rsix` | same folder | RSI context (correction limits, timeouts) |
| `ros_rsi.src` / `.dat` | `KRC:\R1\Program\` | KRL program that starts RSI |

Rules
- Every change to a file in this folder: ticket + lab-owner approval + commit + entry in `CHANGELOG.md`.
- Before/after screenshots of TOOL_DATA / LOAD_DATA changes go in `docs/inventory/`.
- Generate first versions with kuka_drivers' `generate_krc_rsi_config.py --client-ip 172.31.1.101`
  (see its `--help`) and diff against what is on the controller before deploying anything.
