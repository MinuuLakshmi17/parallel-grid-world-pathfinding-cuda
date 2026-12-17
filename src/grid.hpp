#pragma once

#include <cstdint>
#include <string>
#include <vector>

// Lightweight 4-connected gridworld.
// Cells are stored in a flat row-major array so the same buffer can be
// copied directly to the GPU (see data()).
//
// Map format (plain text, one row per line):
//   '.'  free cell
//   '#'  obstacle
// All rows must have the same length.
class Grid {
public:
	static constexpr uint8_t FREE = 0;
	static constexpr uint8_t OBSTACLE = 1;

	Grid() = default;
	Grid(int width, int height);  // all cells free

	// Construction helpers
	static Grid random(int width, int height, double obstacleDensity, uint32_t seed);

	// Dimensions
	int width() const { return width_; }
	int height() const { return height_; }
	int numCells() const { return width_ * height_; }

	// Index conversion (row-major)
	int index(int x, int y) const { return y * width_ + x; }
	int xOf(int idx) const { return idx % width_; }
	int yOf(int idx) const { return idx / width_; }

	// Queries
	bool inBounds(int x, int y) const;
	bool isFree(int x, int y) const;
	bool isFree(int idx) const { return cells_[idx] == FREE; }

	// Free 4-connected neighbors (up, down, left, right) of a cell index.
	std::vector<int> neighbors(int idx) const;

	// Modification
	void setObstacle(int x, int y, bool blocked = true);

	// Raw access for copying to the GPU
	const uint8_t* data() const { return cells_.data(); }

	// Debug output ('.' / '#')
	std::string toString() const;

private:
	int width_ = 0;
	int height_ = 0;
	std::vector<uint8_t> cells_;
};