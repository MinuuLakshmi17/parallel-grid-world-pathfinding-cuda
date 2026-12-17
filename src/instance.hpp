#pragma once

#include <algorithm>
#include <string>
#include <vector>

#include "grid.hpp"

// A path is the cell index occupied at each timestep, starting at t = 0.
// After the last entry the agent is assumed to stay at its goal forever.
using Path = std::vector<int>;

struct Instance {
    Grid grid;
    std::vector<int> starts;  // cell index per agent
    std::vector<int> goals;   // cell index per agent

    int numAgents() const { return static_cast<int>(starts.size()); }
};

struct Solution {
    bool solved = false;
    std::vector<Path> paths;

    // Position of an agent at time t (stays at final cell after its path ends).
    int positionAt(int agent, int t) const {
        const Path& p = paths[agent];
        return t < static_cast<int>(p.size()) ? p[t] : p.back();
    }

    // Time at which the last agent arrives.
    int makespan() const {
        int m = 0;
        for (const Path& p : paths) m = std::max(m, static_cast<int>(p.size()) - 1);
        return m;
    }

    // Sum over agents of their arrival times.
    int sumOfCosts() const {
        int s = 0;
        for (const Path& p : paths) s += static_cast<int>(p.size()) - 1;
        return s;
    }
};

// Checks that a solution is legal: correct starts/goals, only free cells,
// moves of at most one step, no vertex conflicts, no swap conflicts.
// Returns true if valid; otherwise fills `error` (if non-null) and returns false.
inline bool validate(const Instance& inst, const Solution& sol, std::string* error = nullptr) {
    auto fail = [&](const std::string& msg) {
        if (error) *error = msg;
        return false;
    };

    const int n = inst.numAgents();
    if (static_cast<int>(sol.paths.size()) != n) return fail("wrong number of paths");

    for (int a = 0; a < n; ++a) {
        const Path& p = sol.paths[a];
        if (p.empty()) return fail("agent " + std::to_string(a) + " has an empty path");
        if (p.front() != inst.starts[a]) return fail("agent " + std::to_string(a) + " wrong start");
        if (p.back() != inst.goals[a]) return fail("agent " + std::to_string(a) + " wrong goal");
    }

    const int T = sol.makespan();
    const Grid& g = inst.grid;

    for (int t = 0; t <= T; ++t) {
        std::vector<int> occupant(g.numCells(), -1);
        for (int a = 0; a < n; ++a) {
            const int cell = sol.positionAt(a, t);
            if (!g.isFree(cell)) {
                return fail("agent " + std::to_string(a) + " on obstacle at t=" + std::to_string(t));
            }
            if (occupant[cell] != -1) {
                return fail("vertex conflict between agents " + std::to_string(occupant[cell]) +
                            " and " + std::to_string(a) + " at t=" + std::to_string(t));
            }
            occupant[cell] = a;

            if (t > 0) {
                const int prev = sol.positionAt(a, t - 1);
                const int dist = std::abs(g.xOf(cell) - g.xOf(prev)) +
                                 std::abs(g.yOf(cell) - g.yOf(prev));
                if (dist > 1) {
                    return fail("agent " + std::to_string(a) + " jumps at t=" + std::to_string(t));
                }
            }
        }

        if (t > 0) {
            for (int a = 0; a < n; ++a) {
                const int from = sol.positionAt(a, t - 1);
                const int to = sol.positionAt(a, t);
                if (from == to) continue;
                const int other = occupant[from];  // who is at a's old cell now
                if (other != -1 && sol.positionAt(other, t - 1) == to) {
                    return fail("swap conflict between agents " + std::to_string(a) + " and " +
                                std::to_string(other) + " at t=" + std::to_string(t));
                }
            }
        }
    }
    return true;
}