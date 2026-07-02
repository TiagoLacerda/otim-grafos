#include "a_star.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

namespace
{
    constexpr int BLOCKED = 1;
    constexpr float SQRT_2 = 1.41421356237f;
}

bool AStar::is_blocked(const Grid<int> &grid, int i, int j)
{
    return !grid.in_bounds(i, j) || grid(i, j) == BLOCKED;
}

bool AStar::is_blocked(const Grid<int> &grid, int index)
{
    return grid[index] == BLOCKED;
}

float AStar::movement_cost(Connectivity connectivity, int from_i, int from_j, int to_i, int to_j)
{
    if (connectivity == Connectivity::Eight && is_diagonal_move(from_i, from_j, to_i, to_j))
    {
        return SQRT_2;
    }

    return 1.0f;
}

bool AStar::is_diagonal_move(int from_i, int from_j, int to_i, int to_j)
{
    return from_i != to_i && from_j != to_j;
}

bool AStar::can_move(const Grid<int> &grid, int from_i, int from_j, int to_i, int to_j)
{
    if (is_blocked(grid, to_i, to_j))
    {
        return false;
    }

    if (!is_diagonal_move(from_i, from_j, to_i, to_j))
    {
        return true;
    }

    return !is_blocked(grid, from_i, to_j) && !is_blocked(grid, to_i, from_j);
}

float AStar::heuristic_distance(const Grid<int> &grid, int index, Cell finish, Heuristic heuristic)
{
    auto [i, j] = grid.to_cell(index);

    float dx = std::abs(static_cast<float>(i - finish.i));
    float dy = std::abs(static_cast<float>(j - finish.j));

    switch (heuristic)
    {
    case Heuristic::Manhattan:
        return dx + dy;

    case Heuristic::Euclidean:
        return std::sqrt(dx * dx + dy * dy);

    case Heuristic::Octile:
        return dx + dy + (SQRT_2 - 2.0f) * std::min(dx, dy);
    }

    return 0.0f;
}

float AStar::guideline_deviation(Cell cell, Cell start, Cell finish)
{
    float x = static_cast<float>(cell.j);
    float y = static_cast<float>(cell.i);
    float x1 = static_cast<float>(start.j);
    float y1 = static_cast<float>(start.i);
    float x2 = static_cast<float>(finish.j);
    float y2 = static_cast<float>(finish.i);

    float dx = x2 - x1;
    float dy = y2 - y1;
    float length = std::sqrt(dx * dx + dy * dy);

    if (length == 0.0f)
    {
        return 0.0f;
    }

    return std::abs(dy * x - dx * y + x2 * y1 - y2 * x1) / length;
}

float AStar::local_obstacle_density(const Grid<int> &grid, Cell cell)
{
    constexpr int RADIUS = 2;

    int blocked_count = 0;
    int sampled_count = 0;

    for (int di = -RADIUS; di <= RADIUS; ++di)
    {
        for (int dj = -RADIUS; dj <= RADIUS; ++dj)
        {
            if (di == 0 && dj == 0)
            {
                continue;
            }

            int ni = cell.i + di;
            int nj = cell.j + dj;

            if (!grid.in_bounds(ni, nj))
            {
                continue;
            }

            ++sampled_count;

            if (is_blocked(grid, ni, nj))
            {
                ++blocked_count;
            }
        }
    }

    if (sampled_count == 0)
    {
        return 0.0f;
    }

    return static_cast<float>(blocked_count) / static_cast<float>(sampled_count);
}

float AStar::han_li_weight(float remaining_distance, float start_goal_distance)
{
    if (start_goal_distance <= 0.0f)
    {
        return 1.0f;
    }

    const float progress = remaining_distance / start_goal_distance;

    if (progress > 0.75f)
    {
        return 2.0f;
    }

    if (progress > 0.50f)
    {
        return 1.75f;
    }

    if (progress > 0.25f)
    {
        return 1.50f;
    }

    return 1.0f;
}

float AStar::angle_deviation(Cell cell, Cell start, Cell finish)
{
    float start_x = static_cast<float>(start.j - cell.j);
    float start_y = static_cast<float>(start.i - cell.i);
    float finish_x = static_cast<float>(finish.j - cell.j);
    float finish_y = static_cast<float>(finish.i - cell.i);

    float start_length = std::sqrt(start_x * start_x + start_y * start_y);
    float finish_length = std::sqrt(finish_x * finish_x + finish_y * finish_y);

    if (start_length == 0.0f || finish_length == 0.0f)
    {
        return 0.0f;
    }

    float dot = start_x * finish_x + start_y * finish_y;
    float cosine = std::clamp(dot / (start_length * finish_length), -1.0f, 1.0f);
    float theta = std::acos(cosine);

    return 3.14159265358979323846f - theta;
}

bool AStar::has_line_of_sight(const Grid<int> &grid, Cell start, Cell finish)
{
    if (!grid.in_bounds(start.i, start.j) || !grid.in_bounds(finish.i, finish.j))
    {
        return false;
    }

    int x0 = start.j;
    int y0 = start.i;
    int x1 = finish.j;
    int y1 = finish.i;

    int dx = std::abs(x1 - x0);
    int dy = std::abs(y1 - y0);

    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;

    int err = dx - dy;
    int previous_i = y0;
    int previous_j = x0;

    while (true)
    {
        if (is_blocked(grid, y0, x0))
        {
            return false;
        }

        if (!can_move(grid, previous_i, previous_j, y0, x0))
        {
            return false;
        }

        if (x0 == x1 && y0 == y1)
        {
            return true;
        }

        previous_i = y0;
        previous_j = x0;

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

Path AStar::smooth_path(const Grid<int> &grid, const Path &path, Connectivity connectivity)
{
    if (path.size() < 3 || connectivity == Connectivity::Four)
    {
        return path;
    }

    Path smoothed;
    smoothed.push_back(path.front());

    size_t anchor = 0;

    while (anchor < path.size() - 1)
    {
        size_t next = path.size() - 1;

        while (next > anchor + 1 && !has_line_of_sight(grid, path[anchor], path[next]))
        {
            --next;
        }

        smoothed.push_back(path[next]);
        anchor = next;
    }

    return smoothed;
}

std::vector<std::vector<int>> AStar::compute_neighborhood_map(const Grid<int> &grid, Connectivity connectivity)
{
    std::vector<std::vector<int>> result(grid.n * grid.m);

    constexpr int directions[8][2] = {
        {-1, 0},
        {1, 0},
        {0, -1},
        {0, 1},
        {-1, -1},
        {-1, 1},
        {1, -1},
        {1, 1},
    };

    for (int i = 0; i < grid.n; ++i)
    {
        for (int j = 0; j < grid.m; ++j)
        {
            if (is_blocked(grid, i, j))
            {
                continue;
            }

            int index = grid.to_index(i, j);

            const int direction_count = connectivity == Connectivity::Four ? 4 : 8;

            for (int k = 0; k < direction_count; ++k)
            {
                int ni = i + directions[k][0];
                int nj = j + directions[k][1];

                if (can_move(grid, i, j, ni, nj))
                {
                    result[index].push_back(grid.to_index(ni, nj));
                }
            }
        }
    }

    return result;
}

std::vector<std::vector<int>> AStar::compute_neighborhood_map_directional(
    const Grid<int> &grid,
    Cell start,
    Cell finish,
    Connectivity connectivity)
{
    std::vector<std::vector<int>> result(grid.n * grid.m);

    constexpr int directions[8][2] = {
        {-1, 0},
        {1, 0},
        {0, -1},
        {0, 1},
        {-1, -1},
        {-1, 1},
        {1, -1},
        {1, 1},
    };

    const float goal_i = static_cast<float>(finish.i - start.i);
    const float goal_j = static_cast<float>(finish.j - start.j);
    const float goal_length = std::sqrt(goal_i * goal_i + goal_j * goal_j);

    const int direction_count = connectivity == Connectivity::Four ? 4 : 8;
    std::vector<std::pair<float, int>> ranked_directions;
    ranked_directions.reserve(direction_count);

    for (int k = 0; k < direction_count; ++k)
    {
        const float direction_i = static_cast<float>(directions[k][0]);
        const float direction_j = static_cast<float>(directions[k][1]);
        const float direction_length = std::sqrt(direction_i * direction_i + direction_j * direction_j);
        const float alignment = goal_length > 0.0f ? (goal_i * direction_i + goal_j * direction_j) / (goal_length * direction_length) : 1.0f;

        ranked_directions.push_back({alignment, k});
    }

    std::sort(ranked_directions.begin(), ranked_directions.end(), [](auto a, auto b)
              { return a.first > b.first; });

    const int retained_direction_count = std::min(5, direction_count);

    for (int i = 0; i < grid.n; ++i)
    {
        for (int j = 0; j < grid.m; ++j)
        {
            if (is_blocked(grid, i, j))
            {
                continue;
            }

            int index = grid.to_index(i, j);

            for (int r = 0; r < retained_direction_count; ++r)
            {
                int k = ranked_directions[r].second;
                int ni = i + directions[k][0];
                int nj = j + directions[k][1];

                if (can_move(grid, i, j, ni, nj))
                {
                    result[index].push_back(grid.to_index(ni, nj));
                }
            }
        }
    }

    return result;
}

Path AStar::reconstruct_path(const Grid<int> &grid, const std::vector<int> &parent, int start, int finish)
{
    Path path;

    for (int cell = finish; cell != start; cell = parent[cell])
    {
        path.push_back(grid.to_cell(cell));
    }

    path.push_back(grid.to_cell(start));
    std::reverse(path.begin(), path.end());

    return path;
}

Path AStar::a_star_search(
    const Grid<int> &grid,
    Cell start,
    Cell finish,
    const PriorityScore &priority_score,
    const std::vector<std::vector<int>> &neighborhood,
    Connectivity connectivity,
    SearchStats *stats,
    Path *expanded_cells)
{
    if (stats)
    {
        *stats = {};
    }

    if (expanded_cells)
    {
        expanded_cells->clear();
    }

    if (grid.n == 0 || grid.m == 0 || !grid.in_bounds(start.i, start.j) || !grid.in_bounds(finish.i, finish.j))
    {
        return {};
    }

    int start_index = grid.to_index(start.i, start.j);
    int finish_index = grid.to_index(finish.i, finish.j);

    if (is_blocked(grid, start_index) || is_blocked(grid, finish_index))
    {
        return {};
    }

    constexpr float INF = std::numeric_limits<float>::max() / 3.0f;

    int cell_count = grid.n * grid.m;

    std::vector<float> f_score(cell_count, INF);
    std::vector<float> g_score(cell_count, INF);
    std::vector<int> parent(cell_count, -1);
    std::vector<uint8_t> closed(cell_count, 0);
    auto compare = [](const std::pair<int, float> &a, const std::pair<int, float> &b)
    {
        if (a.second != b.second)
        {
            return a.second > b.second;
        }

        // Deterministic tie-breaking
        return a.first > b.first;
    };

    std::priority_queue<std::pair<int, float>, std::vector<std::pair<int, float>>, decltype(compare)> open(compare);

    g_score[start_index] = 0.0f;
    f_score[start_index] = priority_score(start_index, g_score[start_index]);

    open.push({start_index, f_score[start_index]});
    if (stats)
    {
        stats->pushed_nodes += 1;
        stats->max_open_nodes = std::max(stats->max_open_nodes, static_cast<int>(open.size()));
    }

    while (!open.empty())
    {
        auto [cell, score] = open.top();

        open.pop();

        if (score > f_score[cell])
            continue;

        if (closed[cell])
            continue;

        closed[cell] = 1;

        if (expanded_cells)
        {
            expanded_cells->push_back(grid.to_cell(cell));
        }

        if (stats)
        {
            stats->expanded_nodes += 1;
        }

        if (cell == finish_index)
        {
            return reconstruct_path(grid, parent, start_index, finish_index);
        }

        for (auto neighbor : neighborhood[cell])
        {
            auto [ci, cj] = grid.to_cell(cell);
            auto [ni, nj] = grid.to_cell(neighbor);

            float tentative = g_score[cell] + movement_cost(connectivity, ci, cj, ni, nj);

            if (tentative < g_score[neighbor])
            {
                if (stats)
                {
                    stats->relaxed_edges += 1;
                }

                parent[neighbor] = cell;
                g_score[neighbor] = tentative;
                f_score[neighbor] = priority_score(neighbor, tentative);

                if (!closed[neighbor])
                {
                    open.push({neighbor, f_score[neighbor]});
                    if (stats)
                    {
                        stats->pushed_nodes += 1;
                        stats->max_open_nodes = std::max(stats->max_open_nodes, static_cast<int>(open.size()));
                    }
                }
            }
        }
    }

    return {};
}

Path AStar::bidirectional_a_star_search(
    const Grid<int> &grid,
    Cell start,
    Cell finish,
    const PriorityScore &forward_priority_score,
    const PriorityScore &backward_priority_score,
    const std::vector<std::vector<int>> &neighborhood,
    Connectivity connectivity,
    SearchStats *stats,
    Path *expanded_cells)
{
    if (stats)
    {
        *stats = {};
    }

    if (expanded_cells)
    {
        expanded_cells->clear();
    }

    if (grid.n == 0 || grid.m == 0 || !grid.in_bounds(start.i, start.j) || !grid.in_bounds(finish.i, finish.j))
    {
        return {};
    }

    int start_index = grid.to_index(start.i, start.j);
    int finish_index = grid.to_index(finish.i, finish.j);

    if (is_blocked(grid, start_index) || is_blocked(grid, finish_index))
    {
        return {};
    }

    if (start_index == finish_index)
    {
        if (expanded_cells)
        {
            expanded_cells->push_back(start);
        }

        return {start};
    }

    constexpr float INF = std::numeric_limits<float>::max() / 3.0f;

    int cell_count = grid.n * grid.m;

    std::vector<float> forward_f_score(cell_count, INF);
    std::vector<float> backward_f_score(cell_count, INF);
    std::vector<float> forward_g_score(cell_count, INF);
    std::vector<float> backward_g_score(cell_count, INF);
    std::vector<int> forward_parent(cell_count, -1);
    std::vector<int> backward_parent(cell_count, -1);
    std::vector<uint8_t> forward_closed(cell_count, 0);
    std::vector<uint8_t> backward_closed(cell_count, 0);
    auto compare = [](const std::pair<int, float> &a, const std::pair<int, float> &b)
    {
        if (a.second != b.second)
        {
            return a.second > b.second;
        }

        // Deterministic tie-breaking
        return a.first > b.first;
    };

    std::priority_queue<std::pair<int, float>, std::vector<std::pair<int, float>>, decltype(compare)> forward_open(compare);
    std::priority_queue<std::pair<int, float>, std::vector<std::pair<int, float>>, decltype(compare)> backward_open(compare);

    forward_g_score[start_index] = 0.0f;
    forward_f_score[start_index] = forward_priority_score(start_index, forward_g_score[start_index]);
    forward_open.push({start_index, forward_f_score[start_index]});

    backward_g_score[finish_index] = 0.0f;
    backward_f_score[finish_index] = backward_priority_score(finish_index, backward_g_score[finish_index]);
    backward_open.push({finish_index, backward_f_score[finish_index]});

    if (stats)
    {
        stats->pushed_nodes += 2;
        stats->max_open_nodes = static_cast<int>(forward_open.size() + backward_open.size());
    }

    int meeting_index = -1;
    float best_path_cost = INF;

    auto maybe_update_meeting = [&](int cell)
    {
        const float path_cost = forward_g_score[cell] + backward_g_score[cell];

        if (path_cost < best_path_cost)
        {
            meeting_index = cell;
            best_path_cost = path_cost;
        }
    };

    auto expand = [&](
                      auto &open,
                      std::vector<float> &f_score,
                      std::vector<float> &g_score,
                      std::vector<int> &parent,
                      std::vector<uint8_t> &closed,
                      const std::vector<float> &opposite_g_score,
                      const PriorityScore &priority_score)
    {
        while (!open.empty())
        {
            auto [cell, score] = open.top();
            open.pop();

            if (score > f_score[cell] || closed[cell])
            {
                continue;
            }

            closed[cell] = 1;

            if (expanded_cells)
            {
                expanded_cells->push_back(grid.to_cell(cell));
            }

            if (stats)
            {
                stats->expanded_nodes += 1;
            }

            if (opposite_g_score[cell] < INF)
            {
                maybe_update_meeting(cell);
            }

            for (auto neighbor : neighborhood[cell])
            {
                auto [ci, cj] = grid.to_cell(cell);
                auto [ni, nj] = grid.to_cell(neighbor);

                float tentative = g_score[cell] + movement_cost(connectivity, ci, cj, ni, nj);

                if (tentative < g_score[neighbor])
                {
                    if (stats)
                    {
                        stats->relaxed_edges += 1;
                    }

                    parent[neighbor] = cell;
                    g_score[neighbor] = tentative;
                    f_score[neighbor] = priority_score(neighbor, tentative);

                    if (!closed[neighbor])
                    {
                        open.push({neighbor, f_score[neighbor]});

                        if (stats)
                        {
                            stats->pushed_nodes += 1;
                            stats->max_open_nodes = std::max(
                                stats->max_open_nodes,
                                static_cast<int>(forward_open.size() + backward_open.size()));
                        }
                    }
                }
            }

            return;
        }
    };

    while (!forward_open.empty() && !backward_open.empty())
    {
        if (forward_open.top().second <= backward_open.top().second)
        {
            expand(
                forward_open,
                forward_f_score,
                forward_g_score,
                forward_parent,
                forward_closed,
                backward_g_score,
                forward_priority_score);
        }
        else
        {
            expand(
                backward_open,
                backward_f_score,
                backward_g_score,
                backward_parent,
                backward_closed,
                forward_g_score,
                backward_priority_score);
        }

        if (meeting_index != -1 &&
            (forward_open.empty() || backward_open.empty() ||
             forward_open.top().second + backward_open.top().second >= best_path_cost))
        {
            break;
        }
    }

    if (meeting_index == -1)
    {
        return {};
    }

    Path path = reconstruct_path(grid, forward_parent, start_index, meeting_index);

    for (int cell = backward_parent[meeting_index]; cell != -1; cell = backward_parent[cell])
    {
        path.push_back(grid.to_cell(cell));
    }

    return path;
}

AStar::SearchResult AStar::dijkstra(
    const Grid<int> &grid,
    Cell start,
    Cell finish,
    bool record_expanded_cells,
    Connectivity connectivity)
{
    const std::vector<std::vector<int>> neighborhood = compute_neighborhood_map(grid, connectivity);
    const PriorityScore priority_score = [](int, float path_cost)
    {
        return path_cost;
    };

    SearchResult result;
    Path *expanded_cells = record_expanded_cells ? &result.expanded_cells : nullptr;
    result.path = a_star_search(grid, start, finish, priority_score, neighborhood, connectivity, &result.stats, expanded_cells);

    if (record_expanded_cells)
    {
        result.unsmoothed_path = result.path;
    }

    return result;
}

AStar::SearchResult AStar::a_star(
    const Grid<int> &grid,
    Cell start,
    Cell finish,
    bool record_expanded_cells,
    Heuristic heuristic,
    Connectivity connectivity)
{
    const std::vector<std::vector<int>> neighborhood = compute_neighborhood_map(grid, connectivity);

    auto priority_score = [&, heuristic](int index, float path_cost)
    {
        const float g = path_cost;
        const float h = heuristic_distance(grid, index, finish, heuristic);
        const float f = g + h;

        return f;
    };

    SearchResult result;
    Path *expanded_cells = record_expanded_cells ? &result.expanded_cells : nullptr;
    result.path = a_star_search(grid, start, finish, priority_score, neighborhood, connectivity, &result.stats, expanded_cells);

    if (record_expanded_cells)
    {
        result.unsmoothed_path = result.path;
    }

    return result;
}

AStar::SearchResult AStar::xiangrong_a_star(
    const Grid<int> &grid,
    Cell start,
    Cell finish,
    bool record_expanded_cells,
    Connectivity connectivity)
{
    const std::vector<std::vector<int>> neighborhood = compute_neighborhood_map(grid, connectivity);

    auto forward_priority_score = [&](int index, float path_cost)
    {
        const float g = path_cost;
        const float h = heuristic_distance(grid, index, finish, Heuristic::Octile);
        const float c = guideline_deviation(grid.to_cell(index), start, finish);
        const float f = g + h + c;

        return f;
    };

    auto backward_priority_score = [&](int index, float path_cost)
    {
        const float g = path_cost;
        const float h = heuristic_distance(grid, index, start, Heuristic::Octile);
        const float c = guideline_deviation(grid.to_cell(index), start, finish);
        const float f = g + h + c;

        return f;
    };

    SearchResult result;
    Path *expanded_cells = record_expanded_cells ? &result.expanded_cells : nullptr;
    result.path = bidirectional_a_star_search(grid, start, finish, forward_priority_score, backward_priority_score, neighborhood, connectivity, &result.stats, expanded_cells);

    if (record_expanded_cells)
    {
        result.unsmoothed_path = result.path;
    }

    return result;
}

AStar::SearchResult AStar::zhang_a_star(
    const Grid<int> &grid,
    Cell start,
    Cell finish,
    bool record_expanded_cells,
    Connectivity connectivity)
{
    const std::vector<std::vector<int>> neighborhood = compute_neighborhood_map(grid, connectivity);

    auto forward_priority_score = [&](int index, float path_cost)
    {
        const float g = path_cost;
        const float h = heuristic_distance(grid, index, finish, Heuristic::Octile);
        const Cell cell = grid.to_cell(index);
        const float density = local_obstacle_density(grid, cell);
        const float lambda = 0.50f + density;
        const float d = guideline_deviation(cell, start, finish);
        const float f = g + h + lambda * d;

        return f;
    };

    auto backward_priority_score = [&](int index, float path_cost)
    {
        const float g = path_cost;
        const float h = heuristic_distance(grid, index, start, Heuristic::Octile);
        const Cell cell = grid.to_cell(index);
        const float density = local_obstacle_density(grid, cell);
        const float lambda = 0.50f + density;
        const float d = guideline_deviation(cell, start, finish);
        const float f = g + h + lambda * d;

        return f;
    };

    SearchResult result;
    Path *expanded_cells = record_expanded_cells ? &result.expanded_cells : nullptr;
    Path unsmoothed_path = bidirectional_a_star_search(
        grid,
        start,
        finish,
        forward_priority_score,
        backward_priority_score,
        neighborhood,
        connectivity,
        &result.stats,
        expanded_cells);
    result.path = smooth_path(grid, unsmoothed_path, connectivity);

    if (record_expanded_cells)
    {
        result.unsmoothed_path = std::move(unsmoothed_path);
    }

    return result;
}

AStar::SearchResult AStar::han_li_a_star(
    const Grid<int> &grid,
    Cell start,
    Cell finish,
    bool record_expanded_cells,
    Connectivity connectivity)
{
    const float R = heuristic_distance(grid, grid.to_index(start.i, start.j), finish, Heuristic::Octile);
    const std::vector<std::vector<int>> neighborhood = compute_neighborhood_map_directional(grid, start, finish, connectivity);

    auto priority_score = [&](int index, float path_cost)
    {
        const float g = path_cost;
        const float h = heuristic_distance(grid, index, finish, Heuristic::Octile);
        const float w = han_li_weight(h, R);
        const float f = g + w * h;

        return f;
    };

    SearchResult result;
    Path *expanded_cells = record_expanded_cells ? &result.expanded_cells : nullptr;
    Path unsmoothed_path = a_star_search(
        grid,
        start,
        finish,
        priority_score,
        neighborhood,
        connectivity,
        &result.stats,
        expanded_cells);
    result.path = smooth_path(grid, unsmoothed_path, connectivity);

    if (record_expanded_cells)
    {
        result.unsmoothed_path = std::move(unsmoothed_path);
    }

    return result;
}

AStar::SearchResult AStar::yin_a_star(
    const Grid<int> &grid,
    Cell start,
    Cell finish,
    bool record_expanded_cells,
    Connectivity connectivity)
{
    const std::vector<std::vector<int>> neighborhood = compute_neighborhood_map(grid, connectivity);

    auto forward_priority_score = [&](int index, float path_cost)
    {
        const float g = path_cost;
        const float h = heuristic_distance(grid, index, finish, Heuristic::Octile);
        const float mu = 1.0f;
        const float c = angle_deviation(grid.to_cell(index), start, finish);
        const float f = g + h + mu * c;

        return f;
    };

    auto backward_priority_score = [&](int index, float path_cost)
    {
        const float g = path_cost;
        const float h = heuristic_distance(grid, index, start, Heuristic::Octile);
        const float mu = 1.0f;
        const float c = angle_deviation(grid.to_cell(index), start, finish);
        const float f = g + h + mu * c;

        return f;
    };

    SearchResult result;
    Path *expanded_cells = record_expanded_cells ? &result.expanded_cells : nullptr;
    Path unsmoothed_path = bidirectional_a_star_search(
        grid,
        start,
        finish,
        forward_priority_score,
        backward_priority_score,
        neighborhood,
        connectivity,
        &result.stats,
        expanded_cells);
    result.path = smooth_path(grid, unsmoothed_path, connectivity);

    if (record_expanded_cells)
    {
        result.unsmoothed_path = std::move(unsmoothed_path);
    }

    return result;
}

AStar::SearchResult AStar::yuanyuan_miao_a_star(
    const Grid<int> &grid,
    Cell start,
    Cell finish,
    bool record_expanded_cells,
    Connectivity connectivity)
{
    const float R = heuristic_distance(grid, grid.to_index(start.i, start.j), finish, Heuristic::Euclidean);
    const std::vector<std::vector<int>> neighborhood = compute_neighborhood_map(grid, connectivity);

    auto forward_priority_score = [&](int index, float path_cost)
    {
        const float g = path_cost;
        const float h = heuristic_distance(grid, index, finish, Heuristic::Euclidean);
        const float w = R > 0.0f ? (R + h) / R : 1.0f;
        const float f = g + w * h;

        return f;
    };

    auto backward_priority_score = [&](int index, float path_cost)
    {
        const float g = path_cost;
        const float h = heuristic_distance(grid, index, start, Heuristic::Euclidean);
        const float w = R > 0.0f ? (R + h) / R : 1.0f;
        const float f = g + w * h;

        return f;
    };

    SearchResult result;
    Path *expanded_cells = record_expanded_cells ? &result.expanded_cells : nullptr;
    Path unsmoothed_path = bidirectional_a_star_search(
        grid,
        start,
        finish,
        forward_priority_score,
        backward_priority_score,
        neighborhood,
        connectivity,
        &result.stats,
        expanded_cells);
    result.path = smooth_path(grid, unsmoothed_path, connectivity);

    if (record_expanded_cells)
    {
        result.unsmoothed_path = std::move(unsmoothed_path);
    }

    return result;
}
