#!/bin/bash
# Parallel learning track (from P5). Nothing here ever talks to the robot: the HPC produces
# files (policy.onnx, metrics), which are validated at L1, then L3 in shadow mode.
#SBATCH --job-name=kr3-reach-ppo
#SBATCH --partition=gpu            # ask the HPC admins for the real partition name
#SBATCH --gres=gpu:1
#SBATCH --cpus-per-task=16
#SBATCH --mem=64G
#SBATCH --time=12:00:00
#SBATCH --array=0-7                # 8 seeds / hyper-parameter sets
#SBATCH --output=logs/%x_%A_%a.out
module load apptainer 2>/dev/null || true
export MUJOCO_GL=egl               # headless rendering (MuJoCo C API)
SEED=$SLURM_ARRAY_TASK_ID
apptainer exec --nv --bind "$SCRATCH:/scratch" kr3_learning.sif \
  kr3_learning_train --env kr3_reach --num-envs 4096 --seed "$SEED" \
  --out "/scratch/kr3/runs/$SLURM_ARRAY_JOB_ID/$SEED"
