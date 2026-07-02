#include "raylib.h"

#include <algorithm>
#include <array>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <dirent.h>
#include <raymath.h>

#include "a_star/a_star.hpp"
#include "grid/grid.hpp"
#include "grid/grid_io.hpp"
#include "utils/utils.hpp"

namespace
{
    constexpr const char *MAPPINGS_PATH = "assets/benchmark_points.csv";
    constexpr Cell NO_ENDPOINT = {-1, -1};
    constexpr float PATH_THICKNESS = 1.0f;
    constexpr int ALGORITHM_COUNT = 7;
    constexpr std::array<Color, ALGORITHM_COUNT> PATH_COLORS = {
        Color{70, 120, 255, 220},
        Color{70, 230, 120, 220},
        Color{255, 210, 60, 220},
        Color{255, 70, 70, 220},
        Color{220, 110, 255, 220},
        Color{120, 255, 210, 220},
        Color{255, 145, 45, 220},
    };
    constexpr std::array<const char *, ALGORITHM_COUNT> PATH_LABELS = {
        "A*",
        "1.3 XiangRong",
        "1.6 Zhang",
        "1.7 Han and Li",
        "1.8 Yin",
        "1.10 Zhang/Zhang",
        "Dijkstra",
    };
    constexpr std::array<float, ALGORITHM_COUNT> PATH_OFFSETS = {
        -0.18f,
        -0.12f,
        -0.06f,
        0.0f,
        0.06f,
        0.12f,
        0.18f,
    };

    bool is_endpoint_placed(Cell endpoint)
    {
        return endpoint != NO_ENDPOINT;
    }

    std::vector<std::string> collect_maps(const std::string &dataset_dir)
    {
        std::vector<std::string> maps;
        DIR *dir = opendir(dataset_dir.c_str());

        if (dir == nullptr)
        {
            return maps;
        }

        dirent *entry = nullptr;

        while ((entry = readdir(dir)) != nullptr)
        {
            std::string name = entry->d_name;

            if (name.size() >= 4 && name.substr(name.size() - 4) == ".map")
            {
                maps.push_back(name);
            }
        }

        closedir(dir);
        std::sort(maps.begin(), maps.end());

        return maps;
    }

    std::map<std::string, int> load_mapping_counts()
    {
        std::map<std::string, int> counts;
        std::ifstream file(MAPPINGS_PATH);

        if (!file)
        {
            return counts;
        }

        std::string line;

        while (std::getline(file, line))
        {
            if (line.empty() || line.rfind("map,", 0) == 0)
            {
                continue;
            }

            std::istringstream input(line);
            std::string map;

            if (std::getline(input, map, ',') && !map.empty())
            {
                ++counts[map];
            }
        }

        return counts;
    }

    bool mappings_file_has_content()
    {
        std::ifstream file(MAPPINGS_PATH);
        return file && file.peek() != std::ifstream::traits_type::eof();
    }

    void append_mapping(const std::string &map_name, Cell start, Cell finish)
    {
        const bool needs_header = !mappings_file_has_content();
        std::ofstream file(MAPPINGS_PATH, std::ios::app);

        if (needs_header)
        {
            file << "map,start_i,start_j,finish_i,finish_j\n";
        }

        file << map_name << ','
             << start.i << ','
             << start.j << ','
             << finish.i << ','
             << finish.j << '\n';
    }

    std::string map_path(const std::string &dataset_dir, const std::string &map_name)
    {
        const char last = dataset_dir.empty() ? '\0' : dataset_dir.back();
        const char *separator = last == '/' || last == '\\' ? "" : "/";
        return dataset_dir + separator + map_name;
    }

    void draw_endpoint(Cell cell, Color color)
    {
        if (is_endpoint_placed(cell))
        {
            DrawRectangle(cell.j, cell.i, 1, 1, color);
        }
    }

    void draw_path(const Path &path, Color color, float offset)
    {
        if (path.size() < 2)
        {
            return;
        }

        for (size_t k = 1; k < path.size(); ++k)
        {
            Cell from = path[k - 1];
            Cell to = path[k];

            Vector2 start_point = {from.j + 0.5f + offset, from.i + 0.5f + offset};
            Vector2 finish_point = {to.j + 0.5f + offset, to.i + 0.5f + offset};

            DrawLineEx(start_point, finish_point, PATH_THICKNESS, color);
        }
    }

    void draw_legend()
    {
        constexpr int x = 12;
        constexpr int y0 = 100;
        constexpr int row_height = 20;
        constexpr int swatch_size = 10;

        for (size_t k = 0; k < PATH_LABELS.size(); ++k)
        {
            int y = y0 + static_cast<int>(k) * row_height;

            DrawRectangle(x, y + 4, swatch_size, swatch_size, PATH_COLORS[k]);
            DrawText(PATH_LABELS[k], x + 18, y, 14, RAYWHITE);
        }
    }
}

int main(int argc, char *argv[])
{
    if (argc != 2)
    {
        std::cerr << "Usage: " << argv[0] << " <map-folder>\n";
        return 1;
    }

    const std::string dataset_dir = argv[1];
    std::vector<std::string> maps = collect_maps(dataset_dir);
    std::map<std::string, int> mapping_counts = load_mapping_counts();
    size_t map_index = 0;

    if (maps.empty())
    {
        std::cerr << "No .map files found in " << dataset_dir << '\n';
        return 1;
    }

    SetConfigFlags(FLAG_WINDOW_RESIZABLE);
    InitWindow(1280, 720, "benchmark_mapper");
    SetTargetFPS(60);

    std::unique_ptr<Grid<int>> grid;
    RenderTexture2D grid_texture = {0};
    bool texture_loaded = false;
    bool grid_dirty = true;
    Cell start = NO_ENDPOINT;
    Cell finish = NO_ENDPOINT;
    std::array<Path, ALGORITHM_COUNT> paths;

    Camera2D camera = {0};
    camera.zoom = 1.0f;

    auto load_current_map = [&]()
    {
        if (texture_loaded)
        {
            UnloadRenderTexture(grid_texture);
            texture_loaded = false;
        }

        grid = std::make_unique<Grid<int>>(grid_from_map(map_path(dataset_dir, maps[map_index])));
        grid_texture = LoadRenderTexture(grid->m, grid->n);
        texture_loaded = true;
        grid_dirty = true;
        start = NO_ENDPOINT;
        finish = NO_ENDPOINT;
        for (auto &path : paths)
        {
            path.clear();
        }

        int screen_width = GetScreenWidth();
        int screen_height = GetScreenHeight();
        float zoom_x = static_cast<float>(screen_width) / grid->m;
        float zoom_y = static_cast<float>(screen_height) / grid->n;

        camera.target = {grid->m * 0.5f, grid->n * 0.5f};
        camera.offset = {screen_width * 0.5f, screen_height * 0.5f};
        camera.zoom = (zoom_x < zoom_y) ? zoom_x : zoom_y;
    };

    auto redraw_grid_texture = [&]()
    {
        BeginTextureMode(grid_texture);
        ClearBackground(GetColor(0x0F0F0FFF));
        draw_int_grid(*grid);
        EndTextureMode();

        grid_dirty = false;
    };

    auto place_endpoint = [&](Cell &endpoint, int i, int j)
    {
        if (!grid->in_bounds(i, j) || (*grid)(i, j) == 1)
        {
            return;
        }

        endpoint = {i, j};
    };

    auto refresh_paths = [&]()
    {
        for (auto &path : paths)
        {
            path.clear();
        }

        if (!is_endpoint_placed(start) || !is_endpoint_placed(finish))
        {
            return;
        }

        paths[0] = AStar::a_star(*grid, start, finish).path;
        paths[1] = AStar::xiangrong_a_star(*grid, start, finish).path;
        paths[2] = AStar::zhang_a_star(*grid, start, finish).path;
        paths[3] = AStar::han_li_a_star(*grid, start, finish).path;
        paths[4] = AStar::yin_a_star(*grid, start, finish).path;
        paths[5] = AStar::yuanyuan_miao_a_star(*grid, start, finish).path;
        paths[6] = AStar::dijkstra(*grid, start, finish).path;
    };

    auto save_current_mapping = [&]()
    {
        if (!is_endpoint_placed(start) || !is_endpoint_placed(finish))
        {
            return;
        }

        append_mapping(maps[map_index], start, finish);
        ++mapping_counts[maps[map_index]];

        start = NO_ENDPOINT;
        finish = NO_ENDPOINT;
        refresh_paths();
    };

    auto move_to_map = [&](size_t next_index)
    {
        if (next_index >= maps.size())
        {
            return;
        }

        map_index = next_index;
        load_current_map();
    };

    load_current_map();

    while (!WindowShouldClose())
    {
        if (IsWindowResized())
        {
            camera.offset = {GetScreenWidth() * 0.5f, GetScreenHeight() * 0.5f};
        }

        if (IsMouseButtonDown(MOUSE_BUTTON_MIDDLE))
        {
            Vector2 delta = Vector2Scale(GetMouseDelta(), -1.0f / camera.zoom);
            camera.target = Vector2Add(camera.target, delta);
        }

        float wheel = GetMouseWheelMove();

        if (wheel != 0.0f)
        {
            Vector2 mouse = GetMousePosition();
            Vector2 world_before = GetScreenToWorld2D(mouse, camera);

            if (wheel < 0.0f)
                camera.zoom *= 0.95f;

            if (wheel > 0.0f)
                camera.zoom *= 1.05f;

            Vector2 world_after = GetScreenToWorld2D(mouse, camera);

            camera.target.x += world_before.x - world_after.x;
            camera.target.y += world_before.y - world_after.y;
        }

        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) || IsMouseButtonPressed(MOUSE_BUTTON_RIGHT))
        {
            Vector2 world = GetScreenToWorld2D(GetMousePosition(), camera);
            int i = static_cast<int>(world.y);
            int j = static_cast<int>(world.x);

            if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT))
            {
                place_endpoint(start, i, j);
                refresh_paths();
            }

            if (IsMouseButtonPressed(MOUSE_BUTTON_RIGHT))
            {
                place_endpoint(finish, i, j);
                refresh_paths();
            }
        }

        if (IsKeyPressed(KEY_BACKSPACE))
        {
            start = NO_ENDPOINT;
            finish = NO_ENDPOINT;
            refresh_paths();
        }

        if (IsKeyPressed(KEY_ENTER))
        {
            save_current_mapping();
        }

        if (IsKeyPressed(KEY_N))
        {
            move_to_map(map_index + 1);
        }

        if (IsKeyPressed(KEY_P) && map_index > 0)
        {
            move_to_map(map_index - 1);
        }

        if (grid_dirty)
        {
            redraw_grid_texture();
        }

        BeginDrawing();
        ClearBackground(GetColor(0x0F0F0FFF));

        BeginMode2D(camera);

        Rectangle source = {0.0f, 0.0f, static_cast<float>(grid_texture.texture.width), -static_cast<float>(grid_texture.texture.height)};
        Rectangle destination = {0.0f, 0.0f, static_cast<float>(grid->m), static_cast<float>(grid->n)};
        Vector2 origin = {0.0f, 0.0f};

        DrawTexturePro(grid_texture.texture, source, destination, origin, 0.0f, WHITE);

        for (size_t k = 0; k < paths.size(); ++k)
        {
            draw_path(paths[k], PATH_COLORS[k], PATH_OFFSETS[k]);
        }

        draw_endpoint(start, GREEN);
        draw_endpoint(finish, RED);

        EndMode2D();

        DrawText(TextFormat("%s (%d/%d) | saved pairs: %d", maps[map_index].c_str(), static_cast<int>(map_index + 1), static_cast<int>(maps.size()), mapping_counts[maps[map_index]]), 12, 12, 18, RAYWHITE);
        DrawText("Left click: start | Right click: end | Enter: save pair | N/P: next/prev map | Backspace: clear | Middle drag/wheel: pan/zoom", 12, 36, 14, RAYWHITE);
        DrawText(TextFormat("start: (%d, %d)   end: (%d, %d)", start.i, start.j, finish.i, finish.j), 12, 56, 14, RAYWHITE);
        DrawText(TextFormat("output: %s", MAPPINGS_PATH), 12, 76, 14, GRAY);
        draw_legend();

        EndDrawing();
    }

    if (texture_loaded)
    {
        UnloadRenderTexture(grid_texture);
    }

    CloseWindow();

    return 0;
}
