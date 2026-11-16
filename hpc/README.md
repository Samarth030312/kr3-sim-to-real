# HPC (Stepwell, Ahmedabad University) - how the KR3 platform runs there

The HPC never talks to the robot. It runs **many simulation cells in parallel** (L0 mock, L2 RSI
simulator, later L1 Gazebo headless) and writes files. Results come back to the cell PC and are
validated there: L2/L1 first, then L3 in shadow. Same code, same image as on the cell PC.

| Workload | Level | Size (estimate) | Why HPC |
|---|---|---|---|
| **P4 twin sweep** (`make_twin_sweep.sh`): H01 at L2 over lag x delay x clock grid, compared with the real H01 of 2026-11-09 | L2 | 56 tasks x ~10 min x 4 cores ~ 40 core-h | one grid point per job, all at once |
| randomized pick / fault campaigns (C01-C05 style, 1000s of trials, seeds) | L0/L2 | 200-2000 core-h | statistics the PC needs days for |
| L1 physics sweeps (friction, mass, grasp), headless Gazebo | L1 | 1-5k core-h | real-time factor < 1 per cell |
| learned policies (P5+, `train_array.slurm`, `kr3_learning.def`) | - | GPU, ~100 GPU-h per sweep | GPU nodes |

## What goes to the HPC, and what does not (2026-11-09)

Use the HPC only where the cell PC is the bottleneck. After the real-arm sessions:

| Work | Where | Why |
|---|---|---|
| Twin identification (dead time + lag) | **cell PC** | `sysid_from_bag` fits the real recordings directly in seconds (C08); no simulation needed |
| P4 twin sweep (`make_twin_sweep.sh`, 162 L2 tasks) | **optional** | now a confirmation of C08's 28 ms + 3 ms, not a search; the cell PC runs 2-3 cells at a time (~5 h) |
| Randomized pick / fault campaigns with the corrected twin, 1000s of seeds | **HPC** | statistics (rare failures) the PC needs days for |
| L1 physics sweeps (friction, masses, contact grasp #20), headless Gazebo | **HPC** | each cell runs below real time; hundreds of parameter sets |
| Learned policies (P5+, GPU) | **HPC** | GPU nodes |
| Anything that talks to the robot | **never** | outputs are files, validated at L1 then L3 shadow |

## 0. Before the first login (ask the admins, write the answers into `docs/hardware/hpc.md`)

Account and sponsor (faculty), login host, **scheduler (Slurm?)** and partition names, cores and
RAM per node, wall-time limit, `$SCRATCH` path and quota, **Apptainer/Singularity installed?**
(`module avail apptainer`), outbound internet from login/compute nodes, file transfer (rsync/scp
allowed?), max jobs per user. Stepwell runs a Red Hat family OS (RHEL/Rocky): no `apt`, no Docker,
no sudo - everything below works as a normal user.

## 1. On the cell PC: pack (once per code version)

```bash
cd ~/Projects/kr3-cell-platform && git pull          # main, clean
scripts/in_docker.sh "colcon build"                    # ~/.cache/kr3_ws built with kr3:dev
hpc/pack_for_hpc.sh                                    # -> /data/kr3/hpc/kr3_hpc_<sha>.tar
rsync -avP /data/kr3/hpc/kr3_hpc_<sha>.tar <user>@<login-host>:~/kr3/
```

## 2. On the HPC login node: unpack and build the image (once per bundle)

```bash
mkdir -p ~/kr3 && cd ~/kr3 && tar xf kr3_hpc_<sha>.tar
module load apptainer || module load singularity       # name differs per site
apptainer build kr3_dev.sif docker-archive://kr3_dev.tar   # ~10 min, ~1.5 GB, no internet needed
rm kr3_dev.tar
```

If building on the login node is not allowed, run the build as a short batch job (`srun -c 4 --mem 8G
apptainer build ...`), or build `kr3_dev.sif` on the cell PC after installing Apptainer and copy it.

## 3. Smoke test (interactive, 10 minutes) - always before a big array

```bash
srun -c 4 --mem 6G -t 00:20:00 --pty bash
cd ~/kr3 && mkdir -p ~/scratch/kr3/smoke
apptainer exec --cleanenv --containall --bind ~/scratch/kr3/smoke:/runs \
  --bind ~/kr3/install:/ws/install:ro --bind ~/kr3/hpc:/hpc:ro kr3_dev.sif \
  /hpc/run_task.sh smoke "mode:=rsisim auto_arm:=false" \
  "ros2 run kr3_tools kuka_cli status && ros2 run kr3_tools kuka_cli arm --reason smoke && \
   ros2 run kr3_tools fault_inject --ros-args -p fault:=none -p travel:=0.0698 -p speed:=0.1 -p accel:=1.0 -p repeats:=2"
cat ~/scratch/kr3/smoke/command.log            # expect "end error 0.0000 deg" twice
```

## 4. Submit an array

```bash
cd ~/kr3
hpc/make_twin_sweep.sh > tasks_twin.tsv                # 56 tasks
N=$(grep -vc '^#' tasks_twin.tsv)
sbatch --array=0-$((N-1))%32 hpc/kr3_sil_array.slurm tasks_twin.tsv   # at most 32 at a time
squeue -u $USER ; sacct -j <jobid> --format=JobID,State,Elapsed,MaxRSS
```

Each task writes `$SCRATCH/kr3/runs/<jobid>/<index>_<name>/` with `launch.log`, `command.log`,
`task.txt`, the session bag (MCAP), simulator statistics and the command's JSON reports.
Failed tasks: `grep -L "rc 0" */task.txt`; rerun with `--array=<i,j,k>`.

## 5. Bring results home

```bash
rsync -avP <user>@<login-host>:'$SCRATCH/kr3/runs/<jobid>' /data/kr3/runs/hpc/
```

They join `experiments.db` on the cell PC like every other run (class `sil`, level from the task),
and the analysis (`kr3_plot`, `twin_metrics`) runs there.

## Rules

- Nothing here controls the arm. HPC outputs (parameters, policies) are files that pass L1, then
  L3 shadow, before they ever command motion.
- One bundle = one git commit (`GIT_SHA` in the bundle, recorded in every run).
- Isolation is per task: `ROS_DOMAIN_ID` 10-209, `ROS_LOCALHOST_ONLY=1`, Gazebo partition, RSI port
  40000+index (`run_task.sh`). Never run two tasks with the same array index on one node.
- No raw videos or photos of the real cell on the HPC (data only).
