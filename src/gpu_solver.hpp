#pragma once

#include "instance.hpp"

// GPU-heuristic solver.
//
// This is the existing prioritised-planning solver, with exactly
// one change: the per-agent BFS heuristic distances come from
// gpuBfsHeuristics() (GPU when built with CUDA, CPU fallback
// otherwise) instead of from the CPU solver's own queue BFS.
//
// Everything else is intentionally unchanged: agents are planned
// one at a time in longest-trip-first order with space-time A*,
// treating already-planned agents as moving obstacles via a
// reservation table that blocks vertex conflicts, swap conflicts,
// and parking on a goal too early. So, on the same instance, this
// solver should return the same paths, makespan and sum of costs
// as solveCPU(). If it does not, that is a bug in the heuristic,
// not an intended improvement.
//
// Why the planning itself is still on the CPU:
//   Prioritised planning is sequential by construction, because
//   each agent's plan depends on the reservation table built from
//   all earlier agents. Moving the A* search itself to the GPU is
//   a separate, harder step. The honest first GPU step is the
//   heuristic, because the per-agent BFS runs are independent.
//
// Returns solved = false if any agent cannot find a path, exactly
// like solveCPU(). Prioritised planning is fast but not complete,
// so this can happen on solvable instances.
Solution solveGPU(const Instance& inst, int maxTime = 0);
