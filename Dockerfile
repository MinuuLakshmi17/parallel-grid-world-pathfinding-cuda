# Use the official NVIDIA CUDA development image as the base
FROM nvidia/cuda:12.6.0-devel-ubuntu22.04

# Set non-interactive installation to prevent prompts
ENV DEBIAN_FRONTEND=noninteractive

# Install essential C++ development tools
RUN apt-get update && apt-get install -y \
    build-essential \
    cmake \
    git \
    curl \
    && rm -rf /var/lib/apt/lists/*

# Set up a working directory inside the container
WORKDIR /workspace

# (Optional) Set nvcc architecture options if needed natively
# ENV TORCH_CUDA_ARCH_LIST="8.0;8.6;8.9;9.0"

CMD ["/bin/bash"]
