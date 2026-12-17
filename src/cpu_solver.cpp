#include "cpu_solver.hpp"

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

// Exact distance from every cell to `goal`, ignoring other agents.
// Used as the A* heuristic. Unreachable cells get INF.
std::vector<int> bfsDistances(const Grid& grid, int goal) {
    std::vector<int> dist(grid.numCells(), INF);
    std::queue<int> q;
    dist[goal] = 0;
    q.push(goal);
    while (!q.empty()) {
        const int cur = q.front();
        q.pop();
        for (int nb : grid.neighbors(cur)) {
            if (dist[nb] == INF) {
                dist[nb] = dist[cur] + 1;
                q.push(nb);
            }
        }
    }
    return dist;
}

// Stores the paths of already-planned agents so later agents can avoid them.
class ReservationTable {
public:
    explicit ReservationTable(int numCells)
        : permanentFrom_(numCells, INF), lastVisit_(numCells, -1) {}

    // Is `cell` unavailable at time t?
    bool vertexBlocked(int cell, int t) const {
        if (t >= permanentFrom_[cell]) return true;  // an agent parked here
        return occupant_.count(stKey(t, cell)) > 0;
    }

    // Would moving from -> to during [t, t+1] swap places with another agent?
    bool swapBlocked(int from, int to, int t) const {
        auto a = occupant_.find(stKey(t, to));
        if (a == occupant_.end()) return false;
        auto b = occupant_.find(stKey(t + 1, from));
        return b != occupant_.end() && b->second == a->second;
    }

    // Can an agent arrive at `goal` at time t and stay there forever?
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
    std::unordered_map<uint64_t, int> occupant_;  // (time, cell) -> agent
    std::vector<int> permanentFrom_;              // time from which a cell is parked on
    std::vector<int> lastVisit_;                  // last time any planned agent is in a cell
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

    // Min-heap on (f, h): ties prefer nodes closer to the goal.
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

// Starts and goals must be distinct, in bounds, and on free cells.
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

Solution solveCPU(const Instance& inst, int maxTime) {
    Solution sol;
    const int n = inst.numAgents();
    const Grid& grid = inst.grid;

    if (!validInstance(inst)) return sol;
    if (maxTime <= 0) maxTime = grid.numCells() + n;

    // Heuristic: exact single-agent distance to goal.
    std::vector<std::vector<int>> h(n);
    for (int a = 0; a < n; ++a) {
        h[a] = bfsDistances(grid, inst.goals[a]);
        if (h[a][inst.starts[a]] == INF) return sol;  // goal unreachable
    }

    // Priority order: agents with the longest trips plan first.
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
            return sol;  // solved stays false
        }
        rt.reserve(a, path);
        sol.paths[a] = std::move(path);
    }

    sol.solved = true;
    return sol;
}