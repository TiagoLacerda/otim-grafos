#include "raylib.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <raymath.h>

#include "a_star/a_star.hpp"
#include "grid/grid_io.hpp"
#include "grid/grid_utils.hpp"
#include "grid/grid.hpp"
#include "utils/utils.hpp"

constexpr int ALGORITHM_COUNT = 7;
constexpr int HEURISTIC_COUNT = 3;
constexpr float EXPANSION_HEAT_MAX = 1.0f;
constexpr float EXPANSION_HALF_LIFE_SECONDS = 1.0f;
constexpr float EXPANSION_MAX_ALPHA = 180.0f;
constexpr float MIN_VISIBLE_HEAT = 0.01f;
constexpr size_t EXPANSION_ANIMATION_FRAMES = 180;
constexpr int RECORDING_FPS = 60;
constexpr int RECORDING_TAIL_FRAMES = RECORDING_FPS;

constexpr std::array<AStar::Heuristic, HEURISTIC_COUNT> HEURISTICS = {
    AStar::Heuristic::Manhattan,
    AStar::Heuristic::Euclidean,
    AStar::Heuristic::Octile,
};

constexpr std::array<const char *, HEURISTIC_COUNT> HEURISTIC_LABELS = {
    "Manhattan",
    "Euclidean",
    "Octile",
};

constexpr std::array<const char *, HEURISTIC_COUNT> HEURISTIC_SLUGS = {
    "manhattan",
    "euclidean",
    "octile",
};

FILE *open_encoder(const char *command)
{
#ifdef _WIN32
    return _popen(command, "wb");
#else
    return popen(command, "w");
#endif
}

int close_encoder(FILE *encoder)
{
#ifdef _WIN32
    return _pclose(encoder);
#else
    return pclose(encoder);
#endif
}

std::string recording_timestamp()
{
    const auto now = std::chrono::system_clock::now();
    const std::time_t time = std::chrono::system_clock::to_time_t(now);
    const int milliseconds = static_cast<int>(
        std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000);
    std::tm local_time = {};

#ifdef _WIN32
    localtime_s(&local_time, &time);
#else
    localtime_r(&time, &local_time);
#endif

    std::ostringstream timestamp;
    timestamp << std::put_time(&local_time, "%Y%m%d_%H%M%S_")
              << std::setfill('0') << std::setw(3) << milliseconds;
    return timestamp.str();
}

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
    std::array<AStar::SearchResult, ALGORITHM_COUNT> search_results;

    int selected_algorithm = 0;
    int selected_heuristic = 2;
    std::vector<float> expansion_heat(grid.n * grid.m, 0.0f);
    size_t expansion_cursor = 0;
    FILE *encoder = nullptr;
    RenderTexture2D recording_texture = {};
    bool recording_texture_loaded = false;
    bool recording = false;
    int recording_tail_frames = 0;
    std::filesystem::path recording_path;
    std::string recording_status;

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

    auto reset_expansion_animation = [&]()
    {
        std::fill(expansion_heat.begin(), expansion_heat.end(), 0.0f);
        expansion_cursor = 0;
    };

    auto a_star_connectivity = [&]()
    {
        return HEURISTICS[selected_heuristic] == AStar::Heuristic::Manhattan
                   ? AStar::Connectivity::Four
                   : AStar::Connectivity::Eight;
    };

    auto refresh_paths = [&]()
    {
        for (auto &result : search_results)
        {
            result = {};
        }

        reset_expansion_animation();

        if (!is_endpoint_placed(start) || !is_endpoint_placed(finish))
        {
            return;
        }

        constexpr bool RECORD_EXPANDED_CELLS = true;
        search_results[0] = AStar::a_star(
            grid,
            start,
            finish,
            RECORD_EXPANDED_CELLS,
            HEURISTICS[selected_heuristic],
            a_star_connectivity());
        search_results[1] = AStar::xiangrong_a_star(grid, start, finish, RECORD_EXPANDED_CELLS);
        search_results[2] = AStar::zhang_a_star(grid, start, finish, RECORD_EXPANDED_CELLS);
        search_results[3] = AStar::han_li_a_star(grid, start, finish, RECORD_EXPANDED_CELLS);
        search_results[4] = AStar::yin_a_star(grid, start, finish, RECORD_EXPANDED_CELLS);
        search_results[5] = AStar::yuanyuan_miao_a_star(grid, start, finish, RECORD_EXPANDED_CELLS);
        search_results[6] = AStar::dijkstra(
            grid,
            start,
            finish,
            RECORD_EXPANDED_CELLS,
            AStar::Connectivity::Eight);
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

    auto draw_path = [&](const Path &path, Color color)
    {
        auto draw_cell = [&](int i, int j)
        {
            DrawRectangle(j, i, 1, 1, color);
        };

        if (path.empty())
        {
            return;
        }

        draw_cell(path.front().i, path.front().j);

        for (size_t k = 1; k < path.size(); ++k)
        {
            int x0 = path[k - 1].j;
            int y0 = path[k - 1].i;
            const int x1 = path[k].j;
            const int y1 = path[k].i;

            const int dx = std::abs(x1 - x0);
            const int dy = std::abs(y1 - y0);
            const int sx = x0 < x1 ? 1 : -1;
            const int sy = y0 < y1 ? 1 : -1;
            int error = dx - dy;

            while (x0 != x1 || y0 != y1)
            {
                const int doubled_error = 2 * error;

                if (doubled_error > -dy)
                {
                    error -= dy;
                    x0 += sx;
                }

                if (doubled_error < dx)
                {
                    error += dx;
                    y0 += sy;
                }

                draw_cell(y0, x0);
            }
        }
    };

    auto update_expansion_heat = [&](float elapsed)
    {
        elapsed = std::min(elapsed, 0.1f);
        const float decay = std::exp2(-elapsed / EXPANSION_HALF_LIFE_SECONDS);

        for (float &heat : expansion_heat)
        {
            heat *= decay;

            if (heat < MIN_VISIBLE_HEAT)
            {
                heat = 0.0f;
            }
        }

        const Path &expanded_cells = search_results[selected_algorithm].expanded_cells;

        if (expansion_cursor >= expanded_cells.size())
        {
            return;
        }

        const size_t cells_per_frame = std::max(
            size_t{1},
            (expanded_cells.size() + EXPANSION_ANIMATION_FRAMES - 1) / EXPANSION_ANIMATION_FRAMES);
        const size_t frame_end = std::min(expansion_cursor + cells_per_frame, expanded_cells.size());

        while (expansion_cursor < frame_end)
        {
            const Cell cell = expanded_cells[expansion_cursor++];
            expansion_heat[grid.to_index(cell.i, cell.j)] = EXPANSION_HEAT_MAX;
        }
    };

    auto draw_expansion_heat = [&](Color color)
    {
        for (int index = 0; index < grid.n * grid.m; ++index)
        {
            const float heat = expansion_heat[index];

            if (heat <= 0.0f)
            {
                continue;
            }

            const Cell cell = grid.to_cell(index);
            Color heat_color = color;
            heat_color.a = static_cast<unsigned char>(heat * EXPANSION_MAX_ALPHA);
            DrawRectangle(cell.j, cell.i, 1, 1, heat_color);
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

    constexpr std::array<const char *, ALGORITHM_COUNT> PATH_SLUGS = {
        "a_star",
        "xiangrong",
        "zhang",
        "han_li",
        "yin",
        "zhang_zhang",
        "dijkstra",
    };

    auto displayed_path = [&]() -> const Path &
    {
        const AStar::SearchResult &result = search_results[selected_algorithm];
        const bool expansion_complete = expansion_cursor >= result.expanded_cells.size();

        if (!expansion_complete && !result.unsmoothed_path.empty())
        {
            return result.unsmoothed_path;
        }

        return result.path;
    };

    auto draw_scene = [&]()
    {
        draw_grid_texture();

        Color path_color = PATH_COLORS[selected_algorithm];
        path_color.a = 255;

        draw_expansion_heat(PATH_COLORS[selected_algorithm]);
        draw_path(displayed_path(), path_color);
        draw_endpoints();
    };

    auto finish_recording = [&](bool frames_written)
    {
        int encoder_status = -1;

        if (encoder)
        {
            encoder_status = close_encoder(encoder);
            encoder = nullptr;
        }

        if (recording_texture_loaded)
        {
            UnloadRenderTexture(recording_texture);
            recording_texture_loaded = false;
        }

        recording = false;

        if (frames_written && encoder_status == 0)
        {
            recording_status = "Saved: " + recording_path.generic_string();
            std::cout << recording_status << '\n';
        }
        else
        {
            recording_status = "Recording failed; check that ffmpeg is available.";
            std::cerr << recording_status << '\n';
        }
    };

    auto start_recording = [&]()
    {
        if (recording)
        {
            return;
        }

        if (!is_endpoint_placed(start) || !is_endpoint_placed(finish) ||
            search_results[selected_algorithm].expanded_cells.empty())
        {
            recording_status = "Place both endpoints before recording.";
            return;
        }

        std::error_code directory_error;
        std::filesystem::create_directories("recordings", directory_error);

        if (directory_error)
        {
            recording_status = "Could not create the recordings folder.";
            return;
        }

        std::string name = PATH_SLUGS[selected_algorithm];

        if (selected_algorithm == 0)
        {
            name += "_" + std::string(HEURISTIC_SLUGS[selected_heuristic]);
        }

        recording_path = std::filesystem::path("recordings") /
                         (name + "_" + recording_timestamp() + ".mp4");
        recording_texture = LoadRenderTexture(grid.m, grid.n);
        recording_texture_loaded = recording_texture.id != 0;

        if (!recording_texture_loaded)
        {
            recording_status = "Could not create the recording render target.";
            return;
        }

        const bool even_dimensions = grid.m % 2 == 0 && grid.n % 2 == 0;
        const char *pixel_format = even_dimensions ? "yuv420p" : "yuv444p";
        std::ostringstream command;
        command << "ffmpeg -hide_banner -loglevel error -y "
                << "-f rawvideo -pixel_format rgba -video_size " << grid.m << 'x' << grid.n << ' '
                << "-framerate " << RECORDING_FPS << " -i - -an "
                << "-c:v libx264 -preset fast -crf 18 -pix_fmt " << pixel_format << ' '
                << "-movflags +faststart \"" << recording_path.generic_string() << "\"";
        encoder = open_encoder(command.str().c_str());

        if (!encoder)
        {
            UnloadRenderTexture(recording_texture);
            recording_texture_loaded = false;
            recording_status = "Could not start ffmpeg.";
            return;
        }

        reset_expansion_animation();
        recording_tail_frames = RECORDING_TAIL_FRAMES;
        recording = true;
        recording_status = "Recording grid-sized MP4...";
        std::cout << recording_status << ' ' << recording_path.generic_string() << '\n';
    };

    auto write_recording_frame = [&]()
    {
        BeginTextureMode(recording_texture);
        ClearBackground(GetColor(0x0F0F0FFF));
        draw_scene();
        EndTextureMode();

        Image frame = LoadImageFromTexture(recording_texture.texture);
        ImageFlipVertical(&frame);
        ImageFormat(&frame, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8);

        const size_t byte_count = static_cast<size_t>(grid.m) * grid.n * 4;
        const size_t bytes_written = std::fwrite(frame.data, 1, byte_count, encoder);
        UnloadImage(frame);

        return bytes_written == byte_count;
    };

    auto draw_legend = [&]()
    {
        constexpr int x = 12;
        constexpr int swatchSize = 10;
        const AStar::SearchResult &result = search_results[selected_algorithm];
        const Path &path = displayed_path();
        const char *heuristic_label = selected_algorithm == 0
                                          ? HEURISTIC_LABELS[selected_heuristic]
                                          : selected_algorithm == ALGORITHM_COUNT - 1 ? "none"
                                                                                      : "paper default";
        const char *connectivity_label = selected_algorithm == 0
                                             ? (a_star_connectivity() == AStar::Connectivity::Four ? "4" : "8")
                                             : (selected_algorithm == ALGORITHM_COUNT - 1 ? "4" : "8");

        DrawRectangle(0, 0, 650, recording_status.empty() ? 90 : 110, Color{15, 15, 15, 220});
        DrawRectangle(x, 16, swatchSize, swatchSize, PATH_COLORS[selected_algorithm]);
        DrawText(TextFormat("<  %s  >", PATH_LABELS[selected_algorithm]), x + 18, 12, 18, RAYWHITE);
        DrawText("Left/Right: algorithm | Up/Down: A* heuristic | R: record", x, 36, 14, LIGHTGRAY);
        DrawText(
            TextFormat(
                "Heuristic: %s | %s-connected | Expanded: %d | Path waypoints: %d",
                heuristic_label,
                connectivity_label,
                result.stats.expanded_nodes,
                static_cast<int>(path.size())),
            x,
            56,
            14,
            LIGHTGRAY);

        if (!recording_status.empty())
        {
            DrawText(recording_status.c_str(), x, 76, 14, recording ? RED : LIGHTGRAY);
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

        if (!recording && IsKeyPressed(KEY_RIGHT))
        {
            selected_algorithm = (selected_algorithm + 1) % ALGORITHM_COUNT;
            reset_expansion_animation();
        }

        if (!recording && IsKeyPressed(KEY_LEFT))
        {
            selected_algorithm = (selected_algorithm + ALGORITHM_COUNT - 1) % ALGORITHM_COUNT;
            reset_expansion_animation();
        }

        const bool next_heuristic = !recording && IsKeyPressed(KEY_UP);
        const bool previous_heuristic = !recording && IsKeyPressed(KEY_DOWN);

        if (next_heuristic || previous_heuristic)
        {
            const int direction = next_heuristic ? 1 : -1;
            selected_heuristic = (selected_heuristic + direction + HEURISTIC_COUNT) % HEURISTIC_COUNT;
            selected_algorithm = 0;

            if (is_endpoint_placed(start) && is_endpoint_placed(finish))
            {
                constexpr bool RECORD_EXPANDED_CELLS = true;
                search_results[0] = AStar::a_star(
                    grid,
                    start,
                    finish,
                    RECORD_EXPANDED_CELLS,
                    HEURISTICS[selected_heuristic],
                    a_star_connectivity());
            }

            reset_expansion_animation();
        }

        if (!recording && IsMouseButtonDown(MOUSE_BUTTON_LEFT))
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

        if (!recording && IsKeyPressed(KEY_R))
        {
            start_recording();
        }

        const float expansion_elapsed = recording ? 1.0f / RECORDING_FPS : GetFrameTime();
        update_expansion_heat(expansion_elapsed);

        // Render

        if (grid_dirty)
        {
            redraw_grid_texture();
        }

        if (recording)
        {
            if (!write_recording_frame())
            {
                finish_recording(false);
            }
            else if (expansion_cursor >= search_results[selected_algorithm].expanded_cells.size())
            {
                --recording_tail_frames;

                if (recording_tail_frames <= 0)
                {
                    finish_recording(true);
                }
            }
        }

        BeginDrawing();

        ClearBackground(GetColor(0x0F0F0FFF));

        BeginMode2D(camera);

        draw_scene();

        EndMode2D();

        draw_legend();

        EndDrawing();
    }

    if (recording)
    {
        finish_recording(true);
    }

    UnloadRenderTexture(grid_texture);

    CloseWindow();

    return 0;
}
