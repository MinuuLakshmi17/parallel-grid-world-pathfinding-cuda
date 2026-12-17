# Parallel Grid World Pathfinding with CUDA

Multi agent pathfinding on a grid, solved with prioritised planning and space time A star, with the per agent BFS heuristic moved to the GPU using CUDA.

## Course

Built for CS 476/576, Programming Models for Emerging Platforms, at Binghamton University, Fall 2026. The course covers programming models for emerging hardware, with a focus on GPU computing and CUDA. This project applies that material to a real search problem: planning collision free paths for many agents at once, and finding the part of the computation that parallelises cleanly.

## The problem

Agents move on a grid with obstacles. Each agent has a start cell and a goal cell, starts and goals sit inside one connected region, and paths must avoid vertex conflicts, where two agents occupy the same cell at the same time, and swap conflicts, where two agents cross through each other. Instances are generated randomly from width, height, obstacle density, agent count and an optional seed.

## Approach

### CPU solver

Agents are planned one at a time, longest trip first, so the hardest paths claim space early. Each agent is routed with space time A star, using exact BFS distance to its goal as the heuristic. A reservation table records where and when earlier agents will be, blocking vertex conflicts, swap conflicts and parking early on a goal cell that another agent still needs to cross. Every solution is checked by a validator covering starts, goals, free cells, single step moves and both conflict types.

### GPU solver

The planning loop is sequential by design, since each agent depends on the reservations of the agents before it. The BFS heuristics are different. There is one BFS per agent, each independent of the others, which makes them the clean piece to move to the GPU.

The CUDA implementation runs all agents' BFS searches together with level synchronous frontier expansion, one kernel launch per BFS level. The rest of the solver is unchanged, so the GPU program produces the same validated result as the CPU program on the same seed. A CPU fallback implementing the same level synchronous algorithm is selected automatically when CUDA is off, so the GPU solver can be built and tested on a machine with no GPU.

## Results

Benchmarks are in `results.csv`, covering grids from 32 by 32 up to 256 by 256 and up to 300 agents, all runs validated OK on both backends.

The honest summary: kernel launch and transfer overhead dominates on small instances, so the GPU path is far slower there. The gap closes steadily as grid size and agent count grow, reaching rough parity at 128 by 128 with 150 to 200 agents, and a small GPU win at the largest case tested, 256 by 256 with 300 agents, 18.6 seconds against 18.9 seconds on CPU. The parallel BFS work grows with agents times cells, while the sequential planning loop does not parallelise, which is exactly where the remaining time goes. A frontier queue BFS and moving more of the search to the GPU are the natural next steps.

## Build and run

CPU only:

    cmake -S . -B build
    cmake --build build

With CUDA:

    cmake -S . -B build -DMAPF_USE_CUDA=ON -DCMAKE_CUDA_ARCHITECTURES=80
    cmake --build build

Run either binary with width, height, obstacle density, agent count and an optional seed:

    ./build/mapf 32 32 0.15 20 42
    ./build/mapf_gpu 32 32 0.15 20 42

Defaults are a 32 by 32 grid, density 0.15 and 20 agents. Output reports validation status, makespan and sum of costs, and writes the paths to `output.txt`.

Check that CPU and GPU agree across seeds:

    ./run_compare.sh

Run the timing sweep that produced `results.csv`:

    ./benchmark_cpu_vs_gpu.sh

A Dockerfile and devcontainer are included for a CUDA 12.6 environment with GPU access.

## Visualisation

`Visualize.ipynb` renders the paths from `output.txt` with matplotlib. Run the solver first, then run all cells in the notebook.

## Project structure

    src/grid.hpp, src/grid.cpp          grid storage, flat row major for GPU copy
    src/instance.hpp                    random instance generation
    src/cpu_solver.hpp/.cpp             prioritised planning, space time A star, reservation table
    src/gpu_bfs.hpp                     heuristic interface
    src/gpu_bfs.cu                      CUDA level synchronous BFS, all agents at once
    src/gpu_bfs_cpu.cpp                 CPU fallback, same algorithm
    src/gpu_solver.hpp/.cpp             solver using the GPU heuristic
    src/main.cpp, src/main_gpu.cpp      command line drivers
    run_compare.sh                      CPU and GPU agreement check
    benchmark_cpu_vs_gpu.sh             timing sweep
    results.csv                         benchmark results
    Visualize.ipynb                     path visualisation
