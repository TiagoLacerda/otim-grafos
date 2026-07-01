#pragma once

#include "../grid/grid.hpp"

void bresenham(Grid<int> &grid, int value, int startI, int startJ, int endI, int endJ, int thickness);

void bresenham(Grid<int> &grid, int value, int startI, int startJ, int endI, int endJ);
