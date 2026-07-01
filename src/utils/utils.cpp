#include "utils.hpp"

void draw_int_grid(const Grid<int> &grid, Color evenColor, Color oddColor)
{
    for (int i = 0; i < grid.n; ++i)
    {
        for (int j = 0; j < grid.m; ++j)
        {
            int cell = grid(i, j);

            Color color = (i + j) % 2 == 0 ? evenColor : oddColor;

            if (cell == 1)
            {
                color = WHITE;
            }

            if (cell == 2)
            {
                color = GREEN;
            }

            if (cell == 3)
            {
                color = RED;
            }

            if (cell == 4)
            {
                color = BLUE;
            }

            DrawRectangle(j, i, 1, 1, color);
        }
    }
}