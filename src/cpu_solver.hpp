#pragma once

#include "instance.hpp"

// Prioritized planning on the CPU.
// Agents are planned one at a time with space-time A*, each treating the
// already-planned agents as moving obstacles.
//
// maxTime: planning horizon (max arrival time per agent).
//          0 = automatic (numCells + numAgents).
//
// Returns solved = false if any agent cannot find a path. Prioritized
// planning is fast but not complete, so this can happen on solvable instances.
Solution solveCPU(const Instance& inst, int maxTime = 0);