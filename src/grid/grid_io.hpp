#pragma once

#include <string>

#include "grid.hpp"

Grid<int> grid_from_png(const std::string &path, float scale);

Grid<int> grid_from_map(const std::string &path);
