#include "doctest.h"

#include <cstdio>
#include <fstream>

#include "grid_io.hpp"

TEST_CASE("grid_from_map reads map dimensions and traversability")
{
    const char *path = "grid_io.test.map";

    {
        std::ofstream file(path);
        file << "type octile\nheight 2\nwidth 3\nmap\n.S@\nG.T\n";
    }

    Grid<int> grid = grid_from_map(path);
    std::remove(path);

    REQUIRE(grid.n == 2);
    REQUIRE(grid.m == 3);
    CHECK(grid(0, 0) == 0);
    CHECK(grid(0, 1) == 0);
    CHECK(grid(0, 2) == 1);
    CHECK(grid(1, 0) == 0);
    CHECK(grid(1, 1) == 0);
    CHECK(grid(1, 2) == 1);
}

TEST_CASE("grid loaders return an empty grid for invalid input")
{
    CHECK(grid_from_map("missing.map").n == 0);
    CHECK(grid_from_png("missing.png", 0.0f).n == 0);
    CHECK(grid_from_png("missing.png", 1.0f).n == 0);
}
