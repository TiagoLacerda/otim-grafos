#include "doctest.h"

#include <array>
#include <cstdlib>

#include "a_star.hpp"

TEST_CASE("Dijkstra finds an optimal diagonal path and records its expansion")
{
    Grid<int> grid(5, 5, 0);
    const Cell start = {0, 0};
    const Cell finish = {4, 4};

    const AStar::SearchResult dijkstra = AStar::dijkstra(grid, start, finish, true);
    const AStar::SearchResult a_star = AStar::a_star(grid, start, finish, true);

    REQUIRE(dijkstra.path.size() == 5);
    CHECK(dijkstra.path.front() == start);
    CHECK(dijkstra.path.back() == finish);
    CHECK(dijkstra.unsmoothed_path == dijkstra.path);
    CHECK(dijkstra.expanded_cells.front() == start);
    CHECK(dijkstra.expanded_cells.back() == finish);
    CHECK(dijkstra.stats.expanded_nodes == static_cast<int>(dijkstra.expanded_cells.size()));
    CHECK(dijkstra.stats.expanded_nodes > a_star.stats.expanded_nodes);
}

TEST_CASE("Dijkstra returns no path when the goal is unreachable")
{
    Grid<int> grid(3, 3, 0);
    grid(1, 0) = 1;
    grid(1, 1) = 1;
    grid(1, 2) = 1;

    const AStar::SearchResult result = AStar::dijkstra(grid, {0, 0}, {2, 2});

    CHECK(result.path.empty());
}

TEST_CASE("Classic A* supports each visualizer heuristic")
{
    Grid<int> grid(5, 5, 0);
    const AStar::Heuristic heuristics[] = {
        AStar::Heuristic::Manhattan,
        AStar::Heuristic::Euclidean,
        AStar::Heuristic::Octile,
    };

    for (AStar::Heuristic heuristic : heuristics)
    {
        const AStar::SearchResult result = AStar::a_star(grid, {0, 0}, {4, 4}, true, heuristic);

        CHECK_FALSE(result.path.empty());
        CHECK((result.path.front() == Cell{0, 0}));
        CHECK((result.path.back() == Cell{4, 4}));
        CHECK_FALSE(result.expanded_cells.empty());
    }
}

TEST_CASE("Visualization data retains paths before smoothing")
{
    Grid<int> grid(5, 5, 0);
    const AStar::SearchResult recorded = AStar::zhang_a_star(
        grid,
        {0, 0},
        {4, 4},
        true,
        AStar::Connectivity::Eight);
    const AStar::SearchResult unrecorded = AStar::zhang_a_star(
        grid,
        {0, 0},
        {4, 4},
        false,
        AStar::Connectivity::Eight);

    REQUIRE_FALSE(recorded.unsmoothed_path.empty());
    CHECK(recorded.unsmoothed_path.front() == recorded.path.front());
    CHECK(recorded.unsmoothed_path.back() == recorded.path.back());
    CHECK(recorded.unsmoothed_path.size() > recorded.path.size());
    CHECK(unrecorded.unsmoothed_path.empty());
}

TEST_CASE("Connectivity controls diagonal movement for every search entrypoint")
{
    Grid<int> grid(5, 5, 0);
    const Cell start = {0, 0};
    const Cell finish = {4, 4};
    const auto four = AStar::Connectivity::Four;
    const auto eight = AStar::Connectivity::Eight;

    const AStar::SearchResult eight_connected = AStar::dijkstra(grid, start, finish, false, eight);
    const AStar::SearchResult four_connected = AStar::dijkstra(grid, start, finish, false, four);

    CHECK(eight_connected.path.size() == 5);
    CHECK(four_connected.path.size() == 9);

    const std::array<AStar::SearchResult, 6> four_connected_results = {
        AStar::a_star(grid, start, finish, false, AStar::Heuristic::Manhattan, four),
        AStar::xiangrong_a_star(grid, start, finish, false, four),
        AStar::zhang_a_star(grid, start, finish, false, four),
        AStar::han_li_a_star(grid, start, finish, false, four),
        AStar::yin_a_star(grid, start, finish, false, four),
        AStar::yuanyuan_miao_a_star(grid, start, finish, false, four),
    };

    for (const AStar::SearchResult &result : four_connected_results)
    {
        REQUIRE_FALSE(result.path.empty());

        for (size_t i = 1; i < result.path.size(); ++i)
        {
            const int di = std::abs(result.path[i].i - result.path[i - 1].i);
            const int dj = std::abs(result.path[i].j - result.path[i - 1].j);
            CHECK(di + dj == 1);
        }
    }
}
