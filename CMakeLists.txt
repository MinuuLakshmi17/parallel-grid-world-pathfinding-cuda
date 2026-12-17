cmake_minimum_required(VERSION 3.18)
project(mapf LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# NOTE ON THE FILENAME: this file must be named exactly CMakeLists.txt
# (capital C, M and L). The repo previously shipped it as Cmakelists.txt,
# which CMake on Linux does not recognise, so a plain `cmake -S . -B build`
# failed before compiling anything. Renaming it is part of this addition.

# Original CPU program, unchanged.
add_executable(mapf
  src/main.cpp
  src/grid.cpp
  src/cpu_solver.cpp
)
target_include_directories(mapf PRIVATE src)
target_compile_options(mapf PRIVATE -Wall -Wextra)

# GPU-heuristic program.
#   OFF (default): builds mapf_gpu with the CPU fallback BFS, so it
#                  can be built and tested on a machine with no GPU.
#                  Its output should match mapf exactly on the same seed.
#   ON:            builds mapf_gpu with the CUDA BFS in gpu_bfs.cu.
#                  Requires nvcc and a GPU. Set the CUDA architecture
#                  for your GPU explicitly, e.g.:
#                    cmake -S . -B build -DMAPF_USE_CUDA=ON \
#                      -DCMAKE_CUDA_ARCHITECTURES=80
#                  (CMake 3.22 on Ubuntu 22.04 does not support "native".)
option(MAPF_USE_CUDA "Build mapf_gpu with the CUDA BFS" OFF)

if(MAPF_USE_CUDA)
  enable_language(CUDA)
  if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
    message(WARNING "CMAKE_CUDA_ARCHITECTURES is not set; set it to your GPU, e.g. -DCMAKE_CUDA_ARCHITECTURES=80")
  endif()
  add_executable(mapf_gpu
    src/main_gpu.cpp
    src/grid.cpp
    src/gpu_solver.cpp
    src/gpu_bfs.cu
  )
  set_target_properties(mapf_gpu PROPERTIES CUDA_STANDARD 17)
else()
  add_executable(mapf_gpu
    src/main_gpu.cpp
    src/grid.cpp
    src/gpu_solver.cpp
    src/gpu_bfs_cpu.cpp
  )
endif()
target_include_directories(mapf_gpu PRIVATE src)
target_compile_options(mapf_gpu PRIVATE -Wall -Wextra)
