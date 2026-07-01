#include <cmath>
#include <string>

#include "grid.hpp"
#include "grid_utils.hpp"

void bresenham(Grid<int> &grid, int value, int startI, int startJ, int endI, int endJ, int thickness)
{
    if (!grid.in_bounds(startI, startJ) || !grid.in_bounds(endI, endJ))
        return;

    thickness = std::max(1, thickness);
    int radius = thickness / 2;

    auto paint = [&](int i, int j)
    {
        for (int di = -radius; di <= radius; ++di)
        {
            for (int dj = -radius; dj <= radius; ++dj)
            {
                int ni = i + di;
                int nj = j + dj;

                if (grid.in_bounds(ni, nj))
                {
                    grid(ni, nj) = value;
                }
            }
        }
    };

    int x0 = startJ;
    int y0 = startI;
    int x1 = endJ;
    int y1 = endI;

    int dx = std::abs(x1 - x0);
    int dy = std::abs(y1 - y0);

    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;

    int err = dx - dy;

    while (true)
    {
        paint(y0, x0);

        if (x0 == x1 && y0 == y1)
            break;

        int e2 = 2 * err;

        if (e2 > -dy)
        {
            err -= dy;
            x0 += sx;
        }

        if (e2 < dx)
        {
            err += dx;
            y0 += sy;
        }
    }
}

void bresenham(Grid<int> &grid, int value, int startI, int startJ, int endI, int endJ)
{
    if (!grid.in_bounds(startI, startJ) || !grid.in_bounds(endI, endJ))
        return;

    int x0 = startJ;
    int y0 = startI;
    int x1 = endJ;
    int y1 = endI;

    int dx = std::abs(x1 - x0);
    int dy = std::abs(y1 - y0);

    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;

    int err = dx - dy;

    while (true)
    {
        grid(y0, x0) = value;

        if (x0 == x1 && y0 == y1)
            break;

        int e2 = 2 * err;

        if (e2 > -dy)
        {
            err -= dy;
            x0 += sx;
        }

        if (e2 < dx)
        {
            err += dx;
            y0 += sy;
        }
    }
}
