#include "raylib.h"

#include <array>
#include <iostream>

#include <raymath.h>

#include "a_star/a_star.hpp"
#include "grid/grid_io.hpp"
#include "grid/grid_utils.hpp"
#include "grid/grid.hpp"
#include "utils/utils.hpp"

constexpr float PATH_THICKNESS = 1.0f;
constexpr int ALGORITHM_COUNT = 6;

int main(int argc, char *argv[])
{
    if (argc != 2)
    {
        std::cerr << "Usage: " << argv[0] << " <map-file>\n";
        return 1;
    }

    auto grid = grid_from_map(argv[1]);

    if (grid.n == 0 || grid.m == 0)
    {
        std::cerr << "Could not read map: " << argv[1] << '\n';
        return 1;
    }

    SetConfigFlags(FLAG_WINDOW_RESIZABLE);

    InitWindow(1280, 720, "A*");

    RenderTexture2D grid_texture = LoadRenderTexture(grid.m, grid.n);
    bool grid_dirty = true;

    constexpr Cell NO_ENDPOINT = {-1, -1};

    Cell start = NO_ENDPOINT;
    Cell finish = NO_ENDPOINT;
    std::array<Path, ALGORITHM_COUNT> paths;

    int brush = 1;
    bool paths_dirty = false;

    Vector2 lastMousePosition = {-1.0f, -1.0f};

    int screenWidth = GetScreenWidth();
    int screenHeight = GetScreenHeight();

    Camera2D camera = {0};

    camera.zoom = 1.0f;
    camera.target = {grid.m * 0.5f, grid.n * 0.5f};
    camera.offset = {screenWidth * 0.5f, screenHeight * 0.5f};

    float zoomX = (float)screenWidth / grid.m;
    float zoomY = (float)screenHeight / grid.n;

    camera.zoom = (zoomX < zoomY) ? zoomX : zoomY;

    auto in_bounds = [&](int i, int j)
    {
        return i >= 0 && i < grid.n && j >= 0 && j < grid.m;
    };

    auto is_endpoint_placed = [&](Cell endpoint)
    {
        return endpoint != NO_ENDPOINT;
    };

    auto redraw_endpoints = [&]()
    {
        if (is_endpoint_placed(start))
        {
            grid(start.i, start.j) = 2;
        }

        if (is_endpoint_placed(finish))
        {
            grid(finish.i, finish.j) = 3;
        }
    };

    auto redraw_grid_texture = [&]()
    {
        BeginTextureMode(grid_texture);
        ClearBackground(GetColor(0x0F0F0FFF));
        draw_int_grid(grid);
        EndTextureMode();

        grid_dirty = false;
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

        paths[0] = AStar::a_star(grid, start, finish).path;
        paths[1] = AStar::xiangrong_a_star(grid, start, finish).path;
        paths[2] = AStar::zhang_a_star(grid, start, finish).path;
        paths[3] = AStar::han_li_a_star(grid, start, finish).path;
        paths[4] = AStar::yin_a_star(grid, start, finish).path;
        paths[5] = AStar::yuanyuan_miao_a_star(grid, start, finish).path;
    };

    auto place_endpoint = [&](Cell &endpoint, int endpoint_value, int i, int j)
    {
        if (!in_bounds(i, j) || grid(i, j) == 1)
        {
            return;
        }

        if (is_endpoint_placed(endpoint))
        {
            grid(endpoint.i, endpoint.j) = 0;
        }

        grid(i, j) = endpoint_value;
        endpoint = {i, j};

        grid_dirty = true;
        refresh_paths();
    };

    auto draw_grid_texture = [&]()
    {
        Rectangle source = {0.0f, 0.0f, static_cast<float>(grid_texture.texture.width), -static_cast<float>(grid_texture.texture.height)};
        Rectangle destination = {0.0f, 0.0f, static_cast<float>(grid.m), static_cast<float>(grid.n)};
        Vector2 origin = {0.0f, 0.0f};

        DrawTexturePro(grid_texture.texture, source, destination, origin, 0.0f, WHITE);
    };

    auto draw_path = [&](const Path &path, Color color, float offset)
    {
        if (path.size() < 2)
        {
            return;
        }

        for (size_t k = 1; k < path.size(); ++k)
        {
            Cell from = path[k - 1];
            Cell to = path[k];

            Vector2 startPoint = {from.j + 0.5f + offset, from.i + 0.5f + offset};
            Vector2 finishPoint = {to.j + 0.5f + offset, to.i + 0.5f + offset};

            DrawLineEx(startPoint, finishPoint, PATH_THICKNESS, color);
        }
    };

    auto draw_endpoints = [&]()
    {
        if (is_endpoint_placed(start))
        {
            DrawRectangle(start.j, start.i, 1, 1, GREEN);
        }

        if (is_endpoint_placed(finish))
        {
            DrawRectangle(finish.j, finish.i, 1, 1, RED);
        }
    };

    constexpr std::array<Color, ALGORITHM_COUNT> PATH_COLORS = {
        Color{70, 120, 255, 220},
        Color{70, 230, 120, 220},
        Color{255, 210, 60, 220},
        Color{255, 70, 70, 220},
        Color{220, 110, 255, 220},
        Color{120, 255, 210, 220},
    };

    constexpr std::array<const char *, ALGORITHM_COUNT> PATH_LABELS = {
        "A*",
        "1.3 XiangRong",
        "1.6 Zhang",
        "1.7 Han and Li",
        "1.8 Yin",
        "1.10 Zhang/Zhang",
    };

    constexpr std::array<float, ALGORITHM_COUNT> PATH_OFFSETS = {
        -0.15f,
        -0.09f,
        -0.03f,
        0.03f,
        0.09f,
        0.15f,
    };

    auto draw_legend = [&]()
    {
        constexpr int x = 12;
        constexpr int rowHeight = 20;
        constexpr int swatchSize = 10;

        for (size_t k = 0; k < PATH_LABELS.size(); ++k)
        {
            if (PATH_LABELS[k][0] == '\0')
            {
                continue;
            }

            int y = 12 + static_cast<int>(k) * rowHeight;

            DrawRectangle(x, y + 4, swatchSize, swatchSize, PATH_COLORS[k]);
            DrawText(PATH_LABELS[k], x + 18, y, 14, RAYWHITE);
        }
    };

    SetTargetFPS(60);

    while (!WindowShouldClose())
    {
        // Update - Input

        if (IsKeyDown(KEY_W))
        {
            brush = 1;
        }

        if (IsKeyDown(KEY_S))
        {
            brush = 2;
        }

        if (IsKeyDown(KEY_E))
        {
            brush = 3;
        }

        if (IsKeyDown(KEY_X))
        {
            brush = 0;
        }

        if (IsMouseButtonDown(MOUSE_BUTTON_LEFT))
        {
            Vector2 mousePosition = GetMousePosition();

            Vector2 world = GetScreenToWorld2D(mousePosition, camera);

            if (lastMousePosition.x == -1.0f && lastMousePosition.y == -1.0f)
            {
                lastMousePosition = mousePosition;
            }

            Vector2 lastWorld = GetScreenToWorld2D(lastMousePosition, camera);

            int si = static_cast<int>(lastWorld.y);
            int sj = static_cast<int>(lastWorld.x);

            int fi = static_cast<int>(world.y);
            int fj = static_cast<int>(world.x);

            if (in_bounds(si, sj) && in_bounds(fi, fj))
            {
                if (brush == 0)
                {
                    bresenham(grid, 0, si, sj, fi, fj, 3);
                    redraw_endpoints();
                    grid_dirty = true;
                    paths_dirty = true;
                }

                if (brush == 1)
                {
                    bresenham(grid, 1, si, sj, fi, fj, 3);
                    redraw_endpoints();
                    grid_dirty = true;
                    paths_dirty = true;
                }

                if (brush == 2)
                {
                    place_endpoint(start, 2, fi, fj);
                }

                if (brush == 3)
                {
                    place_endpoint(finish, 3, fi, fj);
                }
            }

            lastMousePosition = mousePosition;
        }
        else
        {
            if (paths_dirty)
            {
                refresh_paths();
                paths_dirty = false;
            }

            lastMousePosition = {-1.0f, -1.0f};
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

            Vector2 worldBefore = GetScreenToWorld2D(mouse, camera);

            if (wheel < 0.0f)
                camera.zoom *= 0.95f;

            if (wheel > 0.0f)
                camera.zoom *= 1.05f;

            Vector2 worldAfter = GetScreenToWorld2D(mouse, camera);

            camera.target.x += worldBefore.x - worldAfter.x;
            camera.target.y += worldBefore.y - worldAfter.y;
        }

        // Render

        if (grid_dirty)
        {
            redraw_grid_texture();
        }

        BeginDrawing();

        ClearBackground(GetColor(0x0F0F0FFF));

        BeginMode2D(camera);

        draw_grid_texture();

        for (size_t k = 0; k < paths.size(); ++k)
        {
            draw_path(paths[k], PATH_COLORS[k], PATH_OFFSETS[k]);
        }

        draw_endpoints();

        EndMode2D();

        draw_legend();

        EndDrawing();
    }

    UnloadRenderTexture(grid_texture);

    CloseWindow();

    return 0;
}
