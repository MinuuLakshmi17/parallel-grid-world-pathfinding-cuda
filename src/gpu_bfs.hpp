#pragma once

#include "grid.hpp"

#include <vector>

// GPU BFS addition for the MAPF project.
//
// What this is:
//   The CPU solver uses one exact BFS distance map per agent as its
//   A* heuristic: distance from every cell to that agent's goal,
//   ignoring other agents. Those BFS runs are independent of each
//   other, so they are the cleanest first piece to move to the GPU.
//
// What this module provides:
//   gpuBfsHeuristics(grid, goals) returns, for each agent in order,
//   a vector of length grid.numCells() with the exact BFS distance
//   to that agent's goal, or INT_MAX for unreachable cells.
//   That matches the CPU solver's bfsDistances() result exactly,
//   so swapping the heuristic source does not change the paths
//   when the rest of the planning code is unchanged.
//
// Two implementations, one API:
//   - src/gpu_bfs.cu        : CUDA version, used when the project is
//                             built with MAPF_USE_CUDA=ON.
//   - src/gpu_bfs_cpu.cpp   : CPU version of the same level-synchronous
//                             algorithm, used otherwise. This lets the
//                             GPU solver code and its tests run and be
//                             verified on a machine with no GPU.
//   gpuBfsUsesCuda() tells you which one was linked in.
//
// The CUDA version is level-synchronous: one kernel launch per BFS
// level. Every cell whose distance equals the current level expands
// its free neighbours in parallel, across all agents at once.
// It is simple and correct, not yet the fastest possible BFS.
// A frontier-queue BFS would be a sensible next optimisation.

std::vector<std::vector<int>> gpuBfsHeuristics(const Grid& grid,
                                               const std::vector<int>& goals);

// True only in the CUDA build. False in the CPU fallback build.
bool gpuBfsUsesCuda();
