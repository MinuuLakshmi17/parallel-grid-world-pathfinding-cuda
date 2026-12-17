#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <queue>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>
#include <fstream>

#include "cpu_solver.hpp"
#include "instance.hpp"

// Run Instructions: ./mapf [width height density agents [seed]]
// Width: int
// Height: int
// Density: float (0, 1)
// Seed: int

// Output:
// '#' obstacles, 'S' start, 'G' goal, 'B' both, '.' free.

namespace {

struct Config {
    int width = 32;
    int height = 32;
    double density = 0.15;
    int agents = 20;
    uint32_t seed = 0;
};

void printUsage(const char* prog) {
    std::cout << "Usage: " << prog << " [width height density agents [seed]]\n"
              << "  defaults: 32 32 0.15 20 (random seed)\n";
}

bool parseArgs(int argc, char** argv, Config& cfg) {
    cfg.seed = std::random_device{}();
    if (argc == 1) return true;
    if (argc != 5 && argc != 6) return false;
    try {
        cfg.width = std::stoi(argv[1]);
        cfg.height = std::stoi(argv[2]);
        cfg.density = std::stod(argv[3]);
        cfg.agents = std::stoi(argv[4]);
        if (argc == 6) cfg.seed = static_cast<uint32_t>(std::stoul(argv[5]));
    } catch (const std::exception&) {
        return false;
    }
    return cfg.width > 0 && cfg.height > 0 && cfg.density >= 0.0 && cfg.density < 1.0 &&
           cfg.agents > 0;
}

// All free cells reachable from `origin` (4-connected).
std::vector<int> connectedComponent(const Grid& grid, int origin) {
    std::vector<int> comp;
    std::vector<char> seen(grid.numCells(), 0);
    std::queue<int> q;
    q.push(origin);
    seen[origin] = 1;
    while (!q.empty()) {
        const int cur = q.front();
        q.pop();
        comp.push_back(cur);
        for (int nb : grid.neighbors(cur)) {
            if (!seen[nb]) {
                seen[nb] = 1;
                q.push(nb);
            }
        }
    }
    return comp;
}

// Random map plus random starts and goals, all inside one connected region
// so every agent's goal is reachable. Starts are distinct, goals are distinct.
Instance generateInstance(const Config& cfg) {
    std::mt19937 rng(cfg.seed);
    Instance inst;
    inst.grid = Grid::random(cfg.width, cfg.height, cfg.density, cfg.seed);

    std::vector<int> freeCells;
    for (int i = 0; i < inst.grid.numCells(); ++i) {
        if (inst.grid.isFree(i)) freeCells.push_back(i);
    }
    std::shuffle(freeCells.begin(), freeCells.end(), rng);

    // Try random origins until one lies in a region big enough for all agents.
    std::vector<int> region;
    for (int origin : freeCells) {
        region = connectedComponent(inst.grid, origin);
        if (static_cast<int>(region.size()) >= cfg.agents) break;
        region.clear();
    }
    if (region.empty()) {
        throw std::runtime_error("No connected region large enough for " +
                                 std::to_string(cfg.agents) +
                                 " agents. Lower the density or agent count.");
    }

    std::shuffle(region.begin(), region.end(), rng);
    inst.starts.assign(region.begin(), region.begin() + cfg.agents);
    std::shuffle(region.begin(), region.end(), rng);
    inst.goals.assign(region.begin(), region.begin() + cfg.agents);
    return inst;
}

// Draws the map: '#' obstacles, 'S' start, 'G' goal, 'B' both, '.' free.
void printMap(const Instance& inst) {
    const Grid& g = inst.grid;
    std::vector<char> overlay(g.numCells(), 0);
    for (int s : inst.starts) overlay[s] |= 1;
    for (int t : inst.goals) overlay[t] |= 2;

    for (int y = 0; y < g.height(); ++y) {
        for (int x = 0; x < g.width(); ++x) {
            const int i = g.index(x, y);
            char c = g.isFree(i) ? '.' : '#';
            if (overlay[i] == 1) c = 'S';
            if (overlay[i] == 2) c = 'G';
            if (overlay[i] == 3) c = 'B';
            std::cout << c;
        }
        std::cout << '\n';
    }
}

// Prints a path as (x,y) steps; long paths show only the first and last few.
void printPath(const Grid& g, const Path& path) {
    constexpr size_t HEAD = 8, TAIL = 4;
    const bool elide = path.size() > HEAD + TAIL + 1;
    auto cell = [&](size_t t) {
        std::cout << '(' << g.xOf(path[t]) << ',' << g.yOf(path[t]) << ')';
    };

    for (size_t t = 0; t < path.size(); ++t) {
        if (elide && t == HEAD) {
            std::cout << " -> ... (" << path.size() - HEAD - TAIL << " steps) ...";
            t = path.size() - TAIL - 1;
            continue;
        }
        if (t > 0) std::cout << " -> ";
        cell(t);
    }
    std::cout << '\n';
}

void printInstance(const Grid& g, const std::vector<Path>& paths) {
    std::ofstream outFile("output.txt");
    if (!outFile.is_open()) {
        return; 
    }

    outFile << g.width() << " " << g.height() << std::endl;

    std::vector<int> obstacles;
    for (size_t i = 0; i < g.numCells(); ++i) {
        if (!g.isFree(i)) {
            obstacles.push_back(i);
        }
    }

    if (!obstacles.empty()) {
        outFile << obstacles[0];
        for (size_t i = 1; i < obstacles.size(); ++i) {
            outFile << " " << obstacles[i];
        }
    }
    outFile << std::endl;

    // Print paths for all agents
    for (size_t a = 0; a < paths.size(); ++a) {
        const auto& path = paths[a];
        if (!path.empty()) {
            outFile << path[0];
            for (size_t i = 1; i < path.size(); ++i) {
                outFile << " " << path[i];
            }
        }
        outFile << std::endl;
    }
}

}  // namespace

int main(int argc, char** argv) {
    Config cfg;
    if (!parseArgs(argc, argv, cfg)) {
        printUsage(argv[0]);
        return 1;
    }

    Instance inst;
    try {
        inst = generateInstance(cfg);
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << '\n';
        return 1;
    }

    std::cout << "Instance: " << cfg.width << "x" << cfg.height << " grid, density "
              << cfg.density << ", " << cfg.agents << " agents, seed " << cfg.seed << "\n\n";

    if (cfg.width <= 64 && cfg.height <= 40) {
        printMap(inst);
        std::cout << "(S = start, G = goal, B = both, # = obstacle)\n\n";
    }

    const auto t0 = std::chrono::steady_clock::now();
    const Solution sol = solveCPU(inst);
    const auto ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0)
                        .count();

    std::cout << "CPU solver: " << (sol.solved ? "solved" : "FAILED") << " in " << ms << " ms\n";
    if (!sol.solved) return 2;

    std::string error;
    const bool valid = validate(inst, sol, &error);
    std::cout << "Validation: " << (valid ? "OK" : "INVALID (" + error + ")") << '\n'
              << "Makespan: " << sol.makespan() << '\n'
              << "Sum of costs: " << sol.sumOfCosts() << "\n\n";

    const int shown = std::min(3, inst.numAgents());
    for (int a = 0; a < shown; ++a) {
        std::cout << "Agent " << a << ": ";
        printPath(inst.grid, sol.paths[a]);
    }

    std::cout << "Printing input for the visualizer to 'output.txt'" << std::endl;
    printInstance(inst.grid, sol.paths);

    return valid ? 0 : 3;
}
