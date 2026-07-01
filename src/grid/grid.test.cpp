#include "doctest.h"

#include "grid.hpp"

TEST_CASE("Grid stores values and converts coordinates")
{
    Grid<int> grid(2, 3, 7);

    CHECK(grid.n == 2);
    CHECK(grid.m == 3);
    CHECK(grid(1, 2) == 7);

    grid(1, 2) = 9;
    CHECK(grid[5] == 9);
    CHECK(grid.to_index(1, 2) == 5);
    CHECK((grid.to_cell(4) == Cell{1, 1}));
}

TEST_CASE("Grid bounds checks support coordinates and indices")
{
    Grid<int> grid(2, 3, 0);

    CHECK(grid.in_bounds(0, 0));
    CHECK(grid.in_bounds(1, 2));
    CHECK_FALSE(grid.in_bounds(-1, 0));
    CHECK_FALSE(grid.in_bounds(2, 0));
    CHECK_FALSE(grid.in_bounds(0, 3));

    CHECK(grid.in_bounds(0));
    CHECK(grid.in_bounds(5));
    CHECK_FALSE(grid.in_bounds(-1));
    CHECK_FALSE(grid.in_bounds(6));
}
