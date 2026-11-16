#!/usr/bin/env bash
# make_twin_sweep.sh - task file for the P4 twin sweep: H01 (6 axes x 3 speeds, 4 deg moves) at L2
# over a grid of controller lag [ms] x pure delay [cycles] x clock offset [ppm]. Each result is
# compared with the real H01 (2026-11-09, KR C4 in AUT) to identify the twin's knobs per axis.
#
#   hpc/make_twin_sweep.sh > tasks_twin.tsv
#   sbatch --array=0-$(( $(grep -vc '^#' tasks_twin.tsv) - 1 ))%32 hpc/kr3_sil_array.slurm tasks_twin.tsv
LAGS="${LAGS:-0 4 8 12 16 20 24 28 32}"   # first-order lag time constant [ms]
DELAYS="${DELAYS:-0 1 2 3 4 5 6 7 8}"      # pure delay [RSI cycles of 4 ms]; H01 real: tau 30-31 ms in total
PPMS="${PPMS:-0 50}"                       # controller clock offset
L3="auto_arm:=false max_speed:=0.25 rsi_corr_limit:=5 rsi_corr_mon:=6 rsi_max_late:=10 rsi_max_corr_deg:=5"
echo "# name	launch args	command   (generated $(date -Is))"
for lag in $LAGS; do for d in $DELAYS; do for ppm in $PPMS; do
  name="twin_lag${lag}_d${d}_ppm${ppm}"
  printf '%s\t%s\t%s\n' "$name" \
    "mode:=rsisim $L3 rsi_lag_ms:=$lag rsi_delay_cycles:=$d rsi_clock_ppm:=$ppm" \
    "KR3_DIRECT=1 /hpc/H01_sysid_axes.sh $name"
done; done; done
