// CPU fallback implementation of gpuBfsHeuristics().
//
// Compile this file INSTEAD of gpu_bfs.cu in a plain CPU build.
// CMake does this automatically: it adds gpu_bfs.cu only when
// MAPF_USE_CUDA=ON, and gpu_bfs_cpu.cpp otherwise, so the two
// files never define the same symbols twice.
//
// Algorithm: level-synchronous BFS, identical in result to the
// CUDA kernel in gpu_bfs.cu and to the queue BFS in the existing
// CPU solver. A cell first reached at level L is L steps from the
// goal in an unweighted 4-connected grid.

#include "gpu_bfs.hpp"

#include <limits>
#include <vector>

namespace {
constexpr int INF = std::numeric_limits<int>::max();

std::vector<int> bfsLevelSync(const Grid& grid, int goal) {
    const int n = grid.numCells();
    std::vector<int> dist(n, INF);
    if (goal < 0 || goal >= n) return dist;
    dist[goal] = 0;
    for (int level = 0; level < n; ++level) {
        bool changed = false;
        for (int cell = 0; cell < n; ++cell) {
            if (dist[cell] != level) continue;
            for (int nb : grid.neighbors(cell)) {
                if (dist[nb] == INF) {
                    dist[nb] = level + 1;
                    changed = true;
                }
            }
        }
        if (!changed) break;
    }
    return dist;
}
}  // namespace

bool gpuBfsUsesCuda() { return false; }

std::vector<std::vector<int>> gpuBfsHeuristics(const Grid& grid,
                                               const std::vector<int>& goals) {
    std::vector<std::vector<int>> out;
    out.reserve(goals.size());
    for (int goal : goals) {
        out.push_back(bfsLevelSync(grid, goal));
    }
    return out;
}
