#pragma once

#include <functional>
#include <vector>

#include "../cell/cell.hpp"
#include "../grid/grid.hpp"

using Path = std::vector<Cell>;

class AStar
{
public:
    enum class Connectivity
    {
        Four,
        Eight
    };

    enum class Heuristic
    {
        Manhattan,
        Euclidean,
        Octile
    };

    struct SearchStats
    {
        int expanded_nodes = 0;
        int relaxed_edges = 0;
        int pushed_nodes = 0;
        int max_open_nodes = 0;
    };

    struct SearchResult
    {
        Path path;
        Path unsmoothed_path;
        Path expanded_cells;
        SearchStats stats;
    };

    /// Dijkstra — optimal uniform-cost search without a heuristic.
    static SearchResult dijkstra(
        const Grid<int> &grid,
        Cell start,
        Cell finish,
        bool record_expanded_cells = false,
        Connectivity connectivity = Connectivity::Eight);

    /// Baseline: classic A* with a selectable distance heuristic.
    static SearchResult a_star(
        const Grid<int> &grid,
        Cell start,
        Cell finish,
        bool record_expanded_cells = false,
        Heuristic heuristic = Heuristic::Octile,
        Connectivity connectivity = Connectivity::Eight);

    /// 1.3, Group 2, XiangRong et al — bidirectional search with guide-line deviation.
    static SearchResult xiangrong_a_star(
        const Grid<int> &grid,
        Cell start,
        Cell finish,
        bool record_expanded_cells = false,
        Connectivity connectivity = Connectivity::Eight);

    /// 1.6, Group 2, Zhang et al — bidirectional search, adaptive axis penalty, smoothed path.
    static SearchResult zhang_a_star(
        const Grid<int> &grid,
        Cell start,
        Cell finish,
        bool record_expanded_cells = false,
        Connectivity connectivity = Connectivity::Eight);

    /// 1.7, Group 3, Han and Li — dynamically weighted heuristic.
    static SearchResult han_li_a_star(
        const Grid<int> &grid,
        Cell start,
        Cell finish,
        bool record_expanded_cells = false,
        Connectivity connectivity = Connectivity::Eight);

    /// 1.8, Group 2, Yin et al — angle-deviation penalty with B-spline smoothing.
    static SearchResult yin_a_star(
        const Grid<int> &grid,
        Cell start,
        Cell finish,
        bool record_expanded_cells = false,
        Connectivity connectivity = Connectivity::Eight);

    /// 1.10, Group 3, Zhang and Zhang — bidirectional search with goal-distance adaptive weight.
    static SearchResult yuanyuan_miao_a_star(
        const Grid<int> &grid,
        Cell start,
        Cell finish,
        bool record_expanded_cells = false,
        Connectivity connectivity = Connectivity::Eight);

private:
    using PriorityScore = std::function<float(int index, float path_cost)>;

    static bool is_blocked(const Grid<int> &grid, int i, int j);
    static bool is_blocked(const Grid<int> &grid, int index);
    static float movement_cost(Connectivity connectivity, int from_i, int from_j, int to_i, int to_j);
    static bool is_diagonal_move(int from_i, int from_j, int to_i, int to_j);
    static bool can_move(const Grid<int> &grid, int from_i, int from_j, int to_i, int to_j);
    static float heuristic_distance(const Grid<int> &grid, int index, Cell finish, Heuristic heuristic);

    /// Group 2 variants: perpendicular distance from cell to the start-finish guideline.
    static float guideline_deviation(Cell cell, Cell start, Cell finish);

    /// 1.6 Zhang: local clutter estimate for adapting the deviation weight.
    static float local_obstacle_density(const Grid<int> &grid, Cell cell);

    /// 1.7 Han-Li: static distance-bucket heuristic weight.
    static float han_li_weight(float remaining_distance, float start_goal_distance);

    /// 1.8 Yin: angular misalignment between start-node and node-goal vectors.
    static float angle_deviation(Cell cell, Cell start, Cell finish);

    /// 1.6 Zhang / 1.7 Han-Li / 1.8 Yin / 1.10 Zhang-Zhang: collision check for discrete path smoothing.
    static bool has_line_of_sight(const Grid<int> &grid, Cell start, Cell finish);

    /// 1.6 Zhang / 1.7 Han-Li / 1.8 Yin / 1.10 Zhang-Zhang: shortcut redundant waypoints when clear.
    static Path smooth_path(const Grid<int> &grid, const Path &path, Connectivity connectivity);

    static std::vector<std::vector<int>> compute_neighborhood_map(const Grid<int> &grid, Connectivity connectivity);

    /// 1.7 Han-Li: keep the five movement directions closest to the start-goal vector.
    static std::vector<std::vector<int>> compute_neighborhood_map_directional(
        const Grid<int> &grid,
        Cell start,
        Cell finish,
        Connectivity connectivity);

    static Path reconstruct_path(const Grid<int> &grid, const std::vector<int> &parent, int start, int finish);

    static Path a_star_search(
        const Grid<int> &grid,
        Cell start,
        Cell finish,
        const PriorityScore &priority_score,
        const std::vector<std::vector<int>> &neighborhood,
        Connectivity connectivity,
        SearchStats *stats = nullptr,
        Path *expanded_cells = nullptr);

    /// 1.3 XiangRong / 1.6 Zhang / 1.8 Yin / 1.10 Zhang-Zhang: expand from both endpoints.
    static Path bidirectional_a_star_search(
        const Grid<int> &grid,
        Cell start,
        Cell finish,
        const PriorityScore &forward_priority_score,
        const PriorityScore &backward_priority_score,
        const std::vector<std::vector<int>> &neighborhood,
        Connectivity connectivity,
        SearchStats *stats = nullptr,
        Path *expanded_cells = nullptr);
};
