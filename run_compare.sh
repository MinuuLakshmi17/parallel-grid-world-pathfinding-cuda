#!/bin/sh
# Compare the CPU solver and the GPU-heuristic solver on the same seeds.
# Usage: ./run_compare.sh [build_dir]
# Exits non-zero if any makespan, sum of costs, or validation line differs.
set -e
BUILD_DIR="${1:-build}"
cmake -S . -B "$BUILD_DIR" > /dev/null
cmake --build "$BUILD_DIR" > /dev/null
fail=0
for spec in "16 12 0.15 5 42" "32 32 0.15 20 1" "32 32 0.15 20 7" "64 64 0.20 40 3"; do
  echo "== $spec =="
  ./"$BUILD_DIR"/mapf $spec > /tmp/mapf_cpu.txt
  ./"$BUILD_DIR"/mapf_gpu $spec > /tmp/mapf_gpu.txt
  cpu=$(grep -E "Validation|Makespan|Sum of costs" /tmp/mapf_cpu.txt)
  gpu=$(grep -E "Validation|Makespan|Sum of costs" /tmp/mapf_gpu.txt)
  echo "CPU: $cpu"
  echo "GPU: $gpu"
  if [ "$cpu" != "$gpu" ]; then
    echo "MISMATCH on $spec"
    fail=1
  fi
done
if [ "$fail" -ne 0 ]; then
  echo "COMPARE FAILED"
  exit 1
fi
echo "COMPARE OK: CPU and GPU-heuristic results match on all tested seeds"
