#include "doctest.h"

#include "grid.hpp"
#include "grid_utils.hpp"

TEST_CASE("Bresenham draws an inclusive diagonal")
{
    Grid<int> grid(4, 4, 0);

    bresenham(grid, 1, 0, 0, 3, 3);

    for (int i = 0; i < 4; ++i)
    {
        for (int j = 0; j < 4; ++j)
        {
            CHECK(grid(i, j) == (i == j ? 1 : 0));
        }
    }
}

TEST_CASE("Thick Bresenham clips paint to the grid")
{
    Grid<int> grid(3, 3, 0);

    bresenham(grid, 5, 0, 0, 0, 0, 3);

    CHECK(grid(0, 0) == 5);
    CHECK(grid(0, 1) == 5);
    CHECK(grid(1, 0) == 5);
    CHECK(grid(1, 1) == 5);
    CHECK(grid(2, 2) == 0);
}

TEST_CASE("Bresenham ignores endpoints outside the grid")
{
    Grid<int> grid(2, 2, 3);

    bresenham(grid, 9, -1, 0, 1, 1);

    CHECK(grid(0, 0) == 3);
    CHECK(grid(1, 1) == 3);
}
