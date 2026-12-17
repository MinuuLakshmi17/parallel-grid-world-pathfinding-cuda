#!/usr/bin/env bash
# Benchmark script comparing CPU (./mapf) vs GPU (./mapf_gpu) MAPF solver runtimes
# across varying grid sizes, obstacle densities, and agent counts.

set -u

CPU_BIN="./mapf"
GPU_BIN="./mapf_gpu"
OUT_CSV="benchmark_results.csv"
SEED=42

# Allow overriding binary paths or output CSV via arguments/environment
if [[ $# -ge 1 ]]; then CPU_BIN="$1"; fi
if [[ $# -ge 2 ]]; then GPU_BIN="$2"; fi
if [[ $# -ge 3 ]]; then OUT_CSV="$3"; fi

if [[ ! -x "$CPU_BIN" ]]; then
    echo "Error: CPU executable '$CPU_BIN' not found or not executable." >&2
    echo "Usage: $0 [cpu_bin] [gpu_bin] [output_csv]" >&2
    exit 1
fi

if [[ ! -x "$GPU_BIN" ]]; then
    echo "Error: GPU executable '$GPU_BIN' not found or not executable." >&2
    echo "Usage: $0 [cpu_bin] [gpu_bin] [output_csv]" >&2
    exit 1
fi

# Test cases: "width height density agents"
TEST_CASES=(
    # Small grids
    "32 32 0.15 10"
    "32 32 0.15 20"
    "32 32 0.25 30"

    # Medium grids (scaling agents & density)
    "64 64 0.10 25"
    "64 64 0.15 50"
    "64 64 0.20 75"
    "64 64 0.25 100"

    # Large grids (where GPU BFS parallelization shines)
    "128 128 0.15 50"
    "128 128 0.15 100"
    "128 128 0.20 150"
    "128 128 0.25 200"

    # Extra-large grids
    "256 256 0.15 100"
    "256 256 0.20 200"
    "256 256 0.20 300"
)

# Write CSV header
echo "width,height,density,agents,seed,gpu_backend,cpu_status,cpu_ms,gpu_status,gpu_ms,speedup" > "$OUT_CSV"

# Print formatted terminal table header
printf "%-10s %-8s %-7s %-12s %-10s %-12s %-10s %-12s %-9s\n" \
    "Grid" "Density" "Agents" "GPU Backend" "CPU Stat" "CPU (ms)" "GPU Stat" "GPU (ms)" "Speedup"
printf "%s\n" "--------------------------------------------------------------------------------------------------"

for tc in "${TEST_CASES[@]}"; do
    read -r W H D A <<< "$tc"

    # Run CPU solver
    cpu_out=$("$CPU_BIN" "$W" "$H" "$D" "$A" "$SEED" 2>&1)
    cpu_rc=$?
    cpu_ms=$(echo "$cpu_out" | awk '/CPU solver:/ {for(i=1;i<=NF;i++) if($i=="in") print $(i+1)}')
    if [[ $cpu_rc -eq 0 && -n "$cpu_ms" ]]; then
        cpu_status="OK"
    elif echo "$cpu_out" | grep -q "FAILED"; then
        cpu_status="FAILED"
        cpu_ms="NA"
    else
        cpu_status="ERR($cpu_rc)"
        cpu_ms="NA"
    fi

    # Run GPU solver
    gpu_out=$("$GPU_BIN" "$W" "$H" "$D" "$A" "$SEED" 2>&1)
    gpu_rc=$?
    gpu_backend=$(echo "$gpu_out" | awk -F': ' '/GPU BFS:/ {print $2}')
    [[ -z "$gpu_backend" ]] && gpu_backend="Unknown"
    gpu_ms=$(echo "$gpu_out" | awk '/GPU solver:/ {for(i=1;i<=NF;i++) if($i=="in") print $(i+1)}')
    if [[ $gpu_rc -eq 0 && -n "$gpu_ms" ]]; then
        gpu_status="OK"
    elif echo "$gpu_out" | grep -q "FAILED"; then
        gpu_status="FAILED"
        gpu_ms="NA"
    else
        gpu_status="ERR($gpu_rc)"
        gpu_ms="NA"
    fi

    # Calculate speedup (CPU_ms / GPU_ms) if both succeeded
    if [[ "$cpu_status" == "OK" && "$gpu_status" == "OK" ]]; then
        speedup=$(awk -v c="$cpu_ms" -v g="$gpu_ms" 'BEGIN { if (g > 0) printf "%.2fx", c / g; else print "NA" }')
        speedup_csv=$(awk -v c="$cpu_ms" -v g="$gpu_ms" 'BEGIN { if (g > 0) printf "%.4f", c / g; else print "NA" }')
    else
        speedup="NA"
        speedup_csv="NA"
    fi

    # Print row to console
    printf "%-10s %-8s %-7s %-12s %-10s %-12s %-10s %-12s %-9s\n" \
        "${W}x${H}" "$D" "$A" "$gpu_backend" "$cpu_status" "$cpu_ms" "$gpu_status" "$gpu_ms" "$speedup"

    # Append row to CSV
    echo "${W},${H},${D},${A},${SEED},${gpu_backend},${cpu_status},${cpu_ms},${gpu_status},${gpu_ms},${speedup_csv}" >> "$OUT_CSV"
done

echo ""
echo "Benchmark complete. Results saved to '$OUT_CSV'."
