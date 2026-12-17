#include "grid.hpp"

#include <fstream>
#include <random>
#include <stdexcept>

Grid::Grid(int width, int height)
	: width_(width), height_(height), cells_(static_cast<size_t>(width) * height, FREE) {
	if (width <= 0 || height <= 0) {
		throw std::invalid_argument("Grid dimensions must be positive");
	}
}

Grid Grid::random(int width, int height, double obstacleDensity, uint32_t seed) {
	Grid grid(width, height);
	std::mt19937 rng(seed);
	std::uniform_real_distribution<double> dist(0.0, 1.0);

	for (int y = 0; y < height; ++y) {
		for (int x = 0; x < width; ++x) {
			if (dist(rng) < obstacleDensity) {
				grid.setObstacle(x, y);
			}
		}
	}
	return grid;
}

bool Grid::inBounds(int x, int y) const {
	return x >= 0 && x < width_ && y >= 0 && y < height_;
}

bool Grid::isFree(int x, int y) const {
	return inBounds(x, y) && cells_[index(x, y)] == FREE;
}

std::vector<int> Grid::neighbors(int idx) const {
	static const int dx[4] = {0, 0, -1, 1};
	static const int dy[4] = {-1, 1, 0, 0};

	const int x = xOf(idx);
	const int y = yOf(idx);

	std::vector<int> result;
	result.reserve(4);
	for (int i = 0; i < 4; ++i) {
		const int nx = x + dx[i];
		const int ny = y + dy[i];
		if (isFree(nx, ny)) {
			result.push_back(index(nx, ny));
		}
	}
	return result;
}

void Grid::setObstacle(int x, int y, bool blocked) {
	if (!inBounds(x, y)) {
		throw std::out_of_range("setObstacle: coordinates out of bounds");
	}
	cells_[index(x, y)] = blocked ? OBSTACLE : FREE;
}

std::string Grid::toString() const {
	std::string out;
	out.reserve(static_cast<size_t>(width_ + 1) * height_);
	for (int y = 0; y < height_; ++y) {
		for (int x = 0; x < width_; ++x) {
			out += (cells_[index(x, y)] == OBSTACLE) ? '#' : '.';
		}
		out += '\n';
	}
	return out;
}