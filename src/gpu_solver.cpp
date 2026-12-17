// GPU-heuristic solver implementation.
//
// Planning code below mirrors cpu_solver.cpp deliberately, so this
// file is self-contained and can be dropped in without editing
// cpu_solver.cpp. The only intentional difference is the heuristic
// source: gpuBfsHeuristics() instead of the CPU queue BFS.
// A future cleanup should factor the shared planning code into one
// header used by both solvers, instead of keeping two copies.

#include "gpu_solver.hpp"

#include "gpu_bfs.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <numeric>
#include <queue>
#include <unordered_map>
#include <unordered_set>

namespace {

constexpr int INF = std::numeric_limits<int>::max();

inline uint64_t stKey(int t, int cell) {
    return (static_cast<uint64_t>(t) << 32) | static_cast<uint32_t>(cell);
}

// Stores the paths of already-planned agents so later agents can avoid them.
class ReservationTable {
public:
    explicit ReservationTable(int numCells)
        : permanentFrom_(numCells, INF), lastVisit_(numCells, -1) {}

    bool vertexBlocked(int cell, int t) const {
        if (t >= permanentFrom_[cell]) return true;
        return occupant_.count(stKey(t, cell)) > 0;
    }

    bool swapBlocked(int from, int to, int t) const {
        auto a = occupant_.find(stKey(t, to));
        if (a == occupant_.end()) return false;
        auto b = occupant_.find(stKey(t + 1, from));
        return b != occupant_.end() && b->second == a->second;
    }

    bool canParkAt(int goal, int t) const {
        return permanentFrom_[goal] == INF && t > lastVisit_[goal];
    }

    void reserve(int agent, const Path& path) {
        for (int t = 0; t < static_cast<int>(path.size()); ++t) {
            occupant_[stKey(t, path[t])] = agent;
            lastVisit_[path[t]] = std::max(lastVisit_[path[t]], t);
        }
        permanentFrom_[path.back()] = static_cast<int>(path.size()) - 1;
    }

private:
    std::unordered_map<uint64_t, int> occupant_;
    std::vector<int> permanentFrom_;
    std::vector<int> lastVisit_;
};

struct Node {
    int cell;
    int t;
    int parent;
};

// Space-time A* for a single agent. Actions: wait or move to a 4-neighbor.
// Returns false if no path with arrival time <= maxTime exists.
bool planAgent(const Grid& grid, int start, int goal, const std::vector<int>& h,
               const ReservationTable& rt, int maxTime, Path& out) {
    std::vector<Node> nodes;
    std::unordered_set<uint64_t> visited;

    struct Entry {
        int f, h, node;
        bool operator>(const Entry& o) const { return f != o.f ? f > o.f : h > o.h; }
    };
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;

    nodes.push_back({start, 0, -1});
    visited.insert(stKey(0, start));
    open.push({h[start], h[start], 0});

    while (!open.empty()) {
        const int idx = open.top().node;
        open.pop();
        const Node cur = nodes[idx];

        if (cur.cell == goal && rt.canParkAt(goal, cur.t)) {
            out.clear();
            for (int i = idx; i != -1; i = nodes[i].parent) out.push_back(nodes[i].cell);
            std::reverse(out.begin(), out.end());
            return true;
        }

        const int nt = cur.t + 1;
        std::vector<int> moves = grid.neighbors(cur.cell);
        moves.push_back(cur.cell);  // wait

        for (int next : moves) {
            if (h[next] == INF || nt + h[next] > maxTime) continue;
            if (rt.vertexBlocked(next, nt)) continue;
            if (next != cur.cell && rt.swapBlocked(cur.cell, next, cur.t)) continue;
            if (!visited.insert(stKey(nt, next)).second) continue;

            nodes.push_back({next, nt, idx});
            open.push({nt + h[next], h[next], static_cast<int>(nodes.size()) - 1});
        }
    }
    return false;
}

bool validInstance(const Instance& inst) {
    const Grid& g = inst.grid;
    if (inst.starts.size() != inst.goals.size()) return false;
    std::unordered_set<int> starts, goals;
    for (int a = 0; a < inst.numAgents(); ++a) {
        const int s = inst.starts[a], t = inst.goals[a];
        if (s < 0 || s >= g.numCells() || t < 0 || t >= g.numCells()) return false;
        if (!g.isFree(s) || !g.isFree(t)) return false;
        if (!starts.insert(s).second || !goals.insert(t).second) return false;
    }
    return true;
}

}  // namespace

Solution solveGPU(const Instance& inst, int maxTime) {
    Solution sol;
    const int n = inst.numAgents();
    const Grid& grid = inst.grid;

    if (!validInstance(inst)) return sol;
    if (maxTime <= 0) maxTime = grid.numCells() + n;

    // The one GPU step: all agents' BFS heuristics, in one call.
    std::vector<std::vector<int>> h = gpuBfsHeuristics(grid, inst.goals);
    if (static_cast<int>(h.size()) != n) return sol;
    for (int a = 0; a < n; ++a) {
        if (h[a][inst.starts[a]] == INF) return sol;  // goal unreachable
    }

    std::vector<int> order(n);
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(), [&](int x, int y) {
        return h[x][inst.starts[x]] > h[y][inst.starts[y]];
    });

    ReservationTable rt(grid.numCells());
    sol.paths.assign(n, Path());

    for (int a : order) {
        Path path;
        if (!planAgent(grid, inst.starts[a], inst.goals[a], h[a], rt, maxTime, path)) {
            sol.paths.clear();
            return sol;
        }
        rt.reserve(a, path);
        sol.paths[a] = std::move(path);
    }

    sol.solved = true;
    return sol;
}
