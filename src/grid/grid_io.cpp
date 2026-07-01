#include "raylib.h"

#include <cmath>
#include <fstream>
#include <sstream>
#include <string>

#include "grid.hpp"
#include "grid_utils.hpp"

Grid<int> grid_from_png(const std::string &path, float scale)
{
    if (scale <= 0.0f)
    {
        return Grid<int>(0, 0, 0);
    }

    Image img = LoadImage(path.c_str());

    if (img.data == nullptr)
    {
        return Grid<int>(0, 0, 0);
    }

    ImageFormat(&img, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8);

    int width = img.width;
    int height = img.height;

    Color *pixels = LoadImageColors(img);

    int m = static_cast<int>(std::ceil(width / scale));
    int n = static_cast<int>(std::ceil(height / scale));

    Grid<int> grid(n, m, 0);

    auto is_opaque = [&](int x, int y)
    {
        return pixels[y * width + x].a > 0;
    };

    for (int i = 0; i < n; ++i)
    {
        for (int j = 0; j < m; ++j)
        {
            int x0 = static_cast<int>(j * scale);
            int y0 = static_cast<int>(i * scale);
            int x1 = static_cast<int>(std::min((j + 1) * scale, (float)width));
            int y1 = static_cast<int>(std::min((i + 1) * scale, (float)height));

            bool filled = false;

            for (int y = y0; y < y1 && !filled; ++y)
            {
                for (int x = x0; x < x1; ++x)
                {
                    if (is_opaque(x, y))
                    {
                        filled = true;
                        break;
                    }
                }
            }

            grid(i, j) = filled ? 1 : 0;
        }
    }

    UnloadImageColors(pixels);
    UnloadImage(img);

    return grid;
}

Grid<int> grid_from_map(const std::string &path)
{
    std::ifstream file(path);

    if (!file)
    {
        return Grid<int>(0, 0, 0);
    }

    std::string line;
    std::string keyword;
    int height = 0;
    int width = 0;

    while (std::getline(file, line))
    {
        std::istringstream input(line);

        input >> keyword;

        if (keyword == "height")
        {
            input >> height;
        }
        else if (keyword == "width")
        {
            input >> width;
        }
        else if (keyword == "map")
        {
            break;
        }
    }

    if (height <= 0 || width <= 0)
    {
        return Grid<int>(0, 0, 0);
    }

    Grid<int> grid(height, width, 0);

    auto is_open = [](char value)
    {
        return value == '.' || value == 'G' || value == 'S';
    };

    for (int i = 0; i < height; ++i)
    {
        if (!std::getline(file, line))
        {
            return Grid<int>(0, 0, 0);
        }

        if (static_cast<int>(line.size()) < width)
        {
            return Grid<int>(0, 0, 0);
        }

        for (int j = 0; j < width; ++j)
        {
            grid(i, j) = is_open(line[j]) ? 0 : 1;
        }
    }

    return grid;
}
