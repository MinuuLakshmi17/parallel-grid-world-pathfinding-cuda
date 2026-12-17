// CUDA implementation of gpuBfsHeuristics().
//
// Build this file only with nvcc, via CMake with MAPF_USE_CUDA=ON.
// It is NOT compiled in a plain CPU build; see gpu_bfs_cpu.cpp
// for the CPU fallback with the same API.
//
// Algorithm (level-synchronous BFS, all agents at once):
//   dist[agent * numCells + cell] starts at INF, except dist[goal] = 0.
//   For level = 0, 1, 2, ... :
//     every thread handles one (agent, cell) pair. If that cell's
//     distance equals the current level, it tries to set each free
//     neighbour that is still INF to level + 1.
//   Stop when a whole level changes nothing.
// Two threads may write the same neighbour with the same value
// (level + 1); that write is benign. The "changed" flag is set
// with atomicExch so the host knows whether to continue.
//
// Correctness note: this is the same result as a queue BFS, because
// a cell first reached at level L is exactly L steps from the goal
// in an unweighted 4-connected grid, and levels are processed in order.
//
// Status: this CUDA code was written and syntax-reviewed, but it was
// NOT run on a GPU in the environment where it was prepared (no GPU
// and no nvcc there). Compile and run it on a CUDA machine before
// trusting timings from it. The CPU fallback in gpu_bfs_cpu.cpp
// implements the same level-synchronous algorithm and WAS tested
// against the existing CPU solver's BFS on random grids.

#include "gpu_bfs.hpp"

#include <cuda_runtime.h>

#include <algorithm>
#include <limits>
#include <vector>

namespace {

constexpr int INF = std::numeric_limits<int>::max();

// CPU level-synchronous BFS, used only as a fallback if a CUDA
// allocation or launch fails mid-run. Same result as the kernel.
std::vector<int> bfsLevelSyncCpu(const Grid& grid, int goal) {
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

__global__ void bfsLevelKernel(const uint8_t* grid, int width, int height,
                               int numCells, int numAgents, int* dist,
                               int level, int* changed) {
    const int idx = blockIdx.x * blockDim.x + threadIdx.x;
    const int total = numAgents * numCells;
    if (idx >= total) return;
    const int agent = idx / numCells;
    const int cell = idx % numCells;
    const int base = agent * numCells;
    if (dist[base + cell] != level) return;

    const int x = cell % width;
    const int y = cell / width;
    const int dx[4] = {0, 0, -1, 1};
    const int dy[4] = {-1, 1, 0, 0};
    for (int i = 0; i < 4; ++i) {
        const int nx = x + dx[i];
        const int ny = y + dy[i];
        if (nx < 0 || nx >= width || ny < 0 || ny >= height) continue;
        const int nb = ny * width + nx;
        if (grid[nb] != Grid::FREE) continue;
        if (dist[base + nb] == INF) {
            dist[base + nb] = level + 1;
            atomicExch(changed, 1);
        }
    }
}

}  // namespace

bool gpuBfsUsesCuda() { return true; }

std::vector<std::vector<int>> gpuBfsHeuristics(const Grid& grid,
                                               const std::vector<int>& goals) {
    const int numCells = grid.numCells();
    const int numAgents = static_cast<int>(goals.size());
    std::vector<std::vector<int>> out;
    out.reserve(numAgents);
    if (numCells <= 0 || numAgents <= 0) return out;

    // Host result, initialised to INF with goals at 0.
    std::vector<int> hDist(static_cast<size_t>(numAgents) * numCells, INF);
    for (int a = 0; a < numAgents; ++a) {
        if (goals[a] >= 0 && goals[a] < numCells) {
            hDist[static_cast<size_t>(a) * numCells + goals[a]] = 0;
        }
    }

    uint8_t* dGrid = nullptr;
    int* dDist = nullptr;
    int* dChanged = nullptr;
    bool ok = true;
    if (cudaMalloc(&dGrid, static_cast<size_t>(numCells)) != cudaSuccess) ok = false;
    if (ok && cudaMalloc(&dDist, hDist.size() * sizeof(int)) != cudaSuccess) ok = false;
    if (ok && cudaMalloc(&dChanged, sizeof(int)) != cudaSuccess) ok = false;
    if (ok && cudaMemcpy(dGrid, grid.data(), static_cast<size_t>(numCells),
                         cudaMemcpyHostToDevice) != cudaSuccess) ok = false;
    if (ok && cudaMemcpy(dDist, hDist.data(), hDist.size() * sizeof(int),
                         cudaMemcpyHostToDevice) != cudaSuccess) ok = false;

    if (ok) {
        const int total = numAgents * numCells;
        const int threads = 256;
        const int blocks = (total + threads - 1) / threads;
        for (int level = 0; level < numCells; ++level) {
            int changed = 0;
            if (cudaMemcpy(dChanged, &changed, sizeof(int),
                           cudaMemcpyHostToDevice) != cudaSuccess) {
                ok = false;
                break;
            }
            bfsLevelKernel<<<blocks, threads>>>(dGrid, grid.width(), grid.height(),
                                                 numCells, numAgents, dDist,
                                                 level, dChanged);
            if (cudaDeviceSynchronize() != cudaSuccess) {
                ok = false;
                break;
            }
            if (cudaMemcpy(&changed, dChanged, sizeof(int),
                           cudaMemcpyDeviceToHost) != cudaSuccess) {
                ok = false;
                break;
            }
            if (changed == 0) break;
        }
    }
    if (ok) {
        if (cudaMemcpy(hDist.data(), dDist, hDist.size() * sizeof(int),
                       cudaMemcpyDeviceToHost) != cudaSuccess) {
            ok = false;
        }
    }
    if (dGrid) cudaFree(dGrid);
    if (dDist) cudaFree(dDist);
    if (dChanged) cudaFree(dChanged);

    if (!ok) {
        // Do not fail the whole solve because the GPU path failed:
        // fall back to the CPU version of the same algorithm.
        out.clear();
        for (int a = 0; a < numAgents; ++a) {
            out.push_back(bfsLevelSyncCpu(grid, goals[a]));
        }
        return out;
    }

    for (int a = 0; a < numAgents; ++a) {
        const int* begin = hDist.data() + static_cast<size_t>(a) * numCells;
        out.emplace_back(begin, begin + numCells);
    }
    return out;
}
