#include <chrono>
#include <cmath>
#include <cstdint>
#include <ctime>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#if defined(__i386__) || defined(__x86_64__) || defined(_M_IX86) || defined(_M_X64)
#include <x86intrin.h>
#endif

#include "a_star/a_star.hpp"
#include "grid/grid.hpp"
#include "grid/grid_io.hpp"

namespace
{
    constexpr const char *DATASET_DIR = "assets/datasets/bg512-map";
    constexpr const char *RESULTS_PATH = "assets/benchmark_results.csv";
    constexpr float SQRT_2 = 1.41421356237f;

    struct Mapping
    {
        int id = 0;
        std::string map_name;
        Cell start;
        Cell finish;
    };

    struct PathMetrics
    {
        bool found = false;
        int waypoint_count = 0;
        int segment_count = 0;
        int turn_count = 0;
        float length = 0.0f;
        float straight_distance = 0.0f;
        float stretch = 0.0f;
        float average_turn_degrees = 0.0f;
        float max_turn_degrees = 0.0f;
    };

    struct TimedResult
    {
        AStar::SearchResult search;
        long long wall_ns = 0;
        long long cpu_clock_ticks = 0;
        unsigned long long cycles = 0;
    };

    struct Algorithm
    {
        std::string name;
        std::function<AStar::SearchResult(const Grid<int> &, Cell, Cell)> run;
    };

    std::string map_path(const std::string &map_name)
    {
        return std::string(DATASET_DIR) + "/" + map_name;
    }

    bool parse_mapping_line(const std::string &line, Mapping &mapping)
    {
        std::istringstream input(line);
        std::string token;

        if (!std::getline(input, mapping.map_name, ',') || mapping.map_name.empty())
        {
            return false;
        }

        if (!std::getline(input, token, ','))
            return false;
        mapping.start.i = std::stoi(token);

        if (!std::getline(input, token, ','))
            return false;
        mapping.start.j = std::stoi(token);

        if (!std::getline(input, token, ','))
            return false;
        mapping.finish.i = std::stoi(token);

        if (!std::getline(input, token, ','))
            return false;
        mapping.finish.j = std::stoi(token);

        return true;
    }

    std::vector<Mapping> load_mappings(const std::string &points_path)
    {
        std::vector<Mapping> mappings;
        std::ifstream file(points_path);

        if (!file)
        {
            return mappings;
        }

        std::string line;
        int id = 0;

        while (std::getline(file, line))
        {
            if (line.empty() || line.rfind("map,", 0) == 0)
            {
                continue;
            }

            Mapping mapping;

            try
            {
                if (parse_mapping_line(line, mapping))
                {
                    mapping.id = id++;
                    mappings.push_back(mapping);
                }
            }
            catch (const std::exception &)
            {
                std::cerr << "Skipping malformed mapping row: " << line << '\n';
            }
        }

        return mappings;
    }

    float distance_between(Cell a, Cell b)
    {
        int di = std::abs(a.i - b.i);
        int dj = std::abs(a.j - b.j);

        if (di == 1 && dj == 1)
        {
            return SQRT_2;
        }

        return std::sqrt(static_cast<float>(di * di + dj * dj));
    }

    float straight_distance(Cell a, Cell b)
    {
        float di = static_cast<float>(a.i - b.i);
        float dj = static_cast<float>(a.j - b.j);
        return std::sqrt(di * di + dj * dj);
    }

    float turn_angle_degrees(Cell a, Cell b, Cell c)
    {
        float ux = static_cast<float>(b.j - a.j);
        float uy = static_cast<float>(b.i - a.i);
        float vx = static_cast<float>(c.j - b.j);
        float vy = static_cast<float>(c.i - b.i);

        float u_len = std::sqrt(ux * ux + uy * uy);
        float v_len = std::sqrt(vx * vx + vy * vy);

        if (u_len == 0.0f || v_len == 0.0f)
        {
            return 0.0f;
        }

        float dot = ux * vx + uy * vy;
        float cosine = std::max(-1.0f, std::min(1.0f, dot / (u_len * v_len)));

        return std::acos(cosine) * 180.0f / 3.14159265358979323846f;
    }

    PathMetrics compute_path_metrics(const Path &path, Cell start, Cell finish)
    {
        PathMetrics metrics;
        metrics.found = !path.empty();
        metrics.waypoint_count = static_cast<int>(path.size());
        metrics.segment_count = path.size() > 1 ? static_cast<int>(path.size() - 1) : 0;
        metrics.straight_distance = straight_distance(start, finish);

        if (!metrics.found)
        {
            return metrics;
        }

        for (size_t k = 1; k < path.size(); ++k)
        {
            metrics.length += distance_between(path[k - 1], path[k]);
        }

        float turn_sum = 0.0f;

        for (size_t k = 2; k < path.size(); ++k)
        {
            float angle = turn_angle_degrees(path[k - 2], path[k - 1], path[k]);

            if (angle > 1.0f)
            {
                ++metrics.turn_count;
                turn_sum += angle;
                metrics.max_turn_degrees = std::max(metrics.max_turn_degrees, angle);
            }
        }

        if (metrics.turn_count > 0)
        {
            metrics.average_turn_degrees = turn_sum / metrics.turn_count;
        }

        if (metrics.straight_distance > 0.0f)
        {
            metrics.stretch = metrics.length / metrics.straight_distance;
        }

        return metrics;
    }

    unsigned long long read_cycles()
    {
#if defined(__i386__) || defined(__x86_64__) || defined(_M_IX86) || defined(_M_X64)
        return __rdtsc();
#else
        return 0;
#endif
    }

    TimedResult run_timed(const Algorithm &algorithm, const Grid<int> &grid, Cell start, Cell finish)
    {
        TimedResult timed;

        std::clock_t cpu_start = std::clock();
        unsigned long long cycles_start = read_cycles();
        auto wall_start = std::chrono::steady_clock::now();

        timed.search = algorithm.run(grid, start, finish);

        auto wall_finish = std::chrono::steady_clock::now();
        unsigned long long cycles_finish = read_cycles();
        std::clock_t cpu_finish = std::clock();

        timed.wall_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(wall_finish - wall_start).count();
        timed.cpu_clock_ticks = static_cast<long long>(cpu_finish - cpu_start);
        timed.cycles = cycles_finish >= cycles_start ? cycles_finish - cycles_start : 0;

        return timed;
    }

    void write_header(std::ofstream &file)
    {
        file << "mapping_id,map,start_i,start_j,finish_i,finish_j,"
             << "algorithm,found,wall_ns,cpu_clock_ticks,cpu_seconds,cycles,"
             << "expanded_nodes,relaxed_edges,pushed_nodes,max_open_nodes,"
             << "waypoints,segments,path_length,straight_distance,stretch,"
             << "turns,avg_turn_degrees,max_turn_degrees\n";
    }
}

int main(int argc, char *argv[])
{
    if (argc != 2)
    {
        std::cerr << "Usage: " << argv[0] << " <benchmark-points.csv>\n";
        return 1;
    }

    const std::string points_path = argv[1];
    std::vector<Mapping> mappings = load_mappings(points_path);

    if (mappings.empty())
    {
        std::cerr << "No benchmark mappings found in " << points_path << '\n';
        return 1;
    }

    const std::vector<Algorithm> algorithms = {
        {"dijkstra", [](const Grid<int> &grid, Cell start, Cell finish)
         { return AStar::dijkstra(grid, start, finish); }},
        {"a_star", [](const Grid<int> &grid, Cell start, Cell finish)
         { return AStar::a_star(grid, start, finish); }},
        {"xiangrong_1_3", [](const Grid<int> &grid, Cell start, Cell finish)
         { return AStar::xiangrong_a_star(grid, start, finish); }},
        {"zhang_1_6", [](const Grid<int> &grid, Cell start, Cell finish)
         { return AStar::zhang_a_star(grid, start, finish); }},
        {"han_li_1_7", [](const Grid<int> &grid, Cell start, Cell finish)
         { return AStar::han_li_a_star(grid, start, finish); }},
        {"yin_1_8", [](const Grid<int> &grid, Cell start, Cell finish)
         { return AStar::yin_a_star(grid, start, finish); }},
        {"yuanyuan_miao_1_10", [](const Grid<int> &grid, Cell start, Cell finish)
         { return AStar::yuanyuan_miao_a_star(grid, start, finish); }},
    };

    std::ofstream results(RESULTS_PATH);

    if (!results)
    {
        std::cerr << "Could not open " << RESULTS_PATH << " for writing\n";
        return 1;
    }

    write_header(results);

    std::map<std::string, Grid<int>> grids;

    for (const Mapping &mapping : mappings)
    {
        if (grids.count(mapping.map_name) == 0)
        {
            grids.emplace(mapping.map_name, grid_from_map(map_path(mapping.map_name)));
        }

        const Grid<int> &grid = grids.at(mapping.map_name);

        if (grid.n == 0 || grid.m == 0)
        {
            std::cerr << "Skipping unreadable map: " << mapping.map_name << '\n';
            continue;
        }

        for (const Algorithm &algorithm : algorithms)
        {
            TimedResult timed = run_timed(algorithm, grid, mapping.start, mapping.finish);
            PathMetrics path = compute_path_metrics(timed.search.path, mapping.start, mapping.finish);
            double cpu_seconds = static_cast<double>(timed.cpu_clock_ticks) / CLOCKS_PER_SEC;

            results << mapping.id << ','
                    << mapping.map_name << ','
                    << mapping.start.i << ','
                    << mapping.start.j << ','
                    << mapping.finish.i << ','
                    << mapping.finish.j << ','
                    << algorithm.name << ','
                    << (path.found ? 1 : 0) << ','
                    << timed.wall_ns << ','
                    << timed.cpu_clock_ticks << ','
                    << cpu_seconds << ','
                    << timed.cycles << ','
                    << timed.search.stats.expanded_nodes << ','
                    << timed.search.stats.relaxed_edges << ','
                    << timed.search.stats.pushed_nodes << ','
                    << timed.search.stats.max_open_nodes << ','
                    << path.waypoint_count << ','
                    << path.segment_count << ','
                    << path.length << ','
                    << path.straight_distance << ','
                    << path.stretch << ','
                    << path.turn_count << ','
                    << path.average_turn_degrees << ','
                    << path.max_turn_degrees << '\n';
        }
    }

    std::cout << "Wrote benchmark results to " << RESULTS_PATH << '\n';

    return 0;
}
