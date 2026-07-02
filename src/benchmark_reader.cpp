#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace
{
    constexpr const char *BASELINE = "a_star";

    struct Row
    {
        int mapping_id = 0;
        std::string map;
        std::string algorithm;
        bool found = false;
        double wall_ns = 0.0;
        double cpu_seconds = 0.0;
        double cycles = 0.0;
        double expanded_nodes = 0.0;
        double relaxed_edges = 0.0;
        double pushed_nodes = 0.0;
        double max_open_nodes = 0.0;
        double waypoints = 0.0;
        double path_length = 0.0;
        double stretch = 0.0;
        double turns = 0.0;
        double avg_turn_degrees = 0.0;
        double max_turn_degrees = 0.0;
    };

    struct Summary
    {
        int rows = 0;
        int found = 0;
        double wall_ns = 0.0;
        double cpu_seconds = 0.0;
        double cycles = 0.0;
        double expanded_nodes = 0.0;
        double relaxed_edges = 0.0;
        double pushed_nodes = 0.0;
        double max_open_nodes = 0.0;
        double waypoints = 0.0;
        double path_length = 0.0;
        double stretch = 0.0;
        double turns = 0.0;
        double avg_turn_degrees = 0.0;
        double max_turn_degrees = 0.0;
    };

    struct Comparison
    {
        int comparable = 0;
        int time_wins = 0;
        int node_wins = 0;
        int length_wins = 0;
        int turn_wins = 0;
        double wall_ratio = 0.0;
        double cycles_ratio = 0.0;
        double expanded_ratio = 0.0;
        double length_ratio = 0.0;
        double stretch_ratio = 0.0;
        double turns_delta = 0.0;
    };

    std::vector<std::string> split_csv_line(const std::string &line)
    {
        std::vector<std::string> parts;
        std::string part;
        std::istringstream input(line);

        while (std::getline(input, part, ','))
        {
            parts.push_back(part);
        }

        return parts;
    }

    int as_int(const std::vector<std::string> &parts, size_t index)
    {
        return index < parts.size() && !parts[index].empty() ? std::stoi(parts[index]) : 0;
    }

    double as_double(const std::vector<std::string> &parts, size_t index)
    {
        return index < parts.size() && !parts[index].empty() ? std::stod(parts[index]) : 0.0;
    }

    std::vector<Row> load_rows(const std::string &results_path)
    {
        std::ifstream file(results_path);
        std::vector<Row> rows;

        if (!file)
        {
            return rows;
        }

        std::string line;
        std::getline(file, line); // header

        while (std::getline(file, line))
        {
            if (line.empty())
            {
                continue;
            }

            std::vector<std::string> parts = split_csv_line(line);

            if (parts.size() < 24)
            {
                std::cerr << "Skipping malformed result row: " << line << '\n';
                continue;
            }

            Row row;
            row.mapping_id = as_int(parts, 0);
            row.map = parts[1];
            row.algorithm = parts[6];
            row.found = as_int(parts, 7) != 0;
            row.wall_ns = as_double(parts, 8);
            row.cpu_seconds = as_double(parts, 10);
            row.cycles = as_double(parts, 11);
            row.expanded_nodes = as_double(parts, 12);
            row.relaxed_edges = as_double(parts, 13);
            row.pushed_nodes = as_double(parts, 14);
            row.max_open_nodes = as_double(parts, 15);
            row.waypoints = as_double(parts, 16);
            row.path_length = as_double(parts, 18);
            row.stretch = as_double(parts, 20);
            row.turns = as_double(parts, 21);
            row.avg_turn_degrees = as_double(parts, 22);
            row.max_turn_degrees = as_double(parts, 23);

            rows.push_back(row);
        }

        return rows;
    }

    void add_row(Summary &summary, const Row &row)
    {
        summary.rows += 1;
        summary.found += row.found ? 1 : 0;
        summary.wall_ns += row.wall_ns;
        summary.cpu_seconds += row.cpu_seconds;
        summary.cycles += row.cycles;
        summary.expanded_nodes += row.expanded_nodes;
        summary.relaxed_edges += row.relaxed_edges;
        summary.pushed_nodes += row.pushed_nodes;
        summary.max_open_nodes += row.max_open_nodes;
        summary.waypoints += row.waypoints;
        summary.path_length += row.path_length;
        summary.stretch += row.stretch;
        summary.turns += row.turns;
        summary.avg_turn_degrees += row.avg_turn_degrees;
        summary.max_turn_degrees += row.max_turn_degrees;
    }

    double avg(double total, int count)
    {
        return count > 0 ? total / count : 0.0;
    }

    double ratio(double value, double baseline)
    {
        return baseline != 0.0 ? value / baseline : 0.0;
    }

    std::string display_name(const std::string &algorithm)
    {
        if (algorithm == "dijkstra")
            return "Dijkstra";
        if (algorithm == "a_star")
            return "A*";
        if (algorithm == "xiangrong_1_3")
            return "1.3 XiangRong";
        if (algorithm == "zhang_1_6")
            return "1.6 Zhang";
        if (algorithm == "han_li_1_7")
            return "1.7 Han and Li";
        if (algorithm == "yin_1_8")
            return "1.8 Yin";
        if (algorithm == "yuanyuan_miao_1_10")
            return "1.10 Zhang/Zhang";

        return algorithm;
    }

    void print_summary_table(const std::map<std::string, Summary> &summaries)
    {
        std::cout << "\nOverall averages per algorithm\n";
        std::cout << std::left << std::setw(23) << "algorithm"
                  << std::right << std::setw(8) << "found"
                  << std::setw(12) << "wall ms"
                  << std::setw(12) << "cycles M"
                  << std::setw(12) << "expanded"
                  << std::setw(12) << "max open"
                  << std::setw(12) << "length"
                  << std::setw(10) << "stretch"
                  << std::setw(9) << "turns"
                  << '\n';

        for (const auto &[algorithm, summary] : summaries)
        {
            std::cout << std::left << std::setw(23) << display_name(algorithm)
                      << std::right << std::setw(4) << summary.found << "/" << std::setw(3) << summary.rows
                      << std::setw(12) << avg(summary.wall_ns, summary.rows) / 1'000'000.0
                      << std::setw(12) << avg(summary.cycles, summary.rows) / 1'000'000.0
                      << std::setw(12) << avg(summary.expanded_nodes, summary.rows)
                      << std::setw(12) << avg(summary.max_open_nodes, summary.rows)
                      << std::setw(12) << avg(summary.path_length, summary.found)
                      << std::setw(10) << avg(summary.stretch, summary.found)
                      << std::setw(9) << avg(summary.turns, summary.found)
                      << '\n';
        }
    }

    void print_comparison_table(const std::map<std::string, Comparison> &comparisons)
    {
        std::cout << "\nRelative to classic A* on matching mappings (lower ratios are better)\n";
        std::cout << std::left << std::setw(23) << "algorithm"
                  << std::right << std::setw(8) << "pairs"
                  << std::setw(11) << "time x"
                  << std::setw(11) << "cycles x"
                  << std::setw(11) << "nodes x"
                  << std::setw(11) << "length x"
                  << std::setw(12) << "stretch x"
                  << std::setw(12) << "turns +/-"
                  << '\n';

        for (const auto &[algorithm, comparison] : comparisons)
        {
            if (algorithm == BASELINE || comparison.comparable == 0)
            {
                continue;
            }

            std::cout << std::left << std::setw(23) << display_name(algorithm)
                      << std::right << std::setw(8) << comparison.comparable
                      << std::setw(11) << avg(comparison.wall_ratio, comparison.comparable)
                      << std::setw(11) << avg(comparison.cycles_ratio, comparison.comparable)
                      << std::setw(11) << avg(comparison.expanded_ratio, comparison.comparable)
                      << std::setw(11) << avg(comparison.length_ratio, comparison.comparable)
                      << std::setw(12) << avg(comparison.stretch_ratio, comparison.comparable)
                      << std::setw(12) << avg(comparison.turns_delta, comparison.comparable)
                      << '\n';
        }
    }

    void print_win_table(const std::map<std::string, Comparison> &comparisons)
    {
        std::cout << "\nWins vs classic A* (count of mappings where metric improved)\n";
        std::cout << std::left << std::setw(23) << "algorithm"
                  << std::right << std::setw(8) << "pairs"
                  << std::setw(9) << "time"
                  << std::setw(9) << "nodes"
                  << std::setw(9) << "length"
                  << std::setw(9) << "turns"
                  << '\n';

        for (const auto &[algorithm, comparison] : comparisons)
        {
            if (algorithm == BASELINE || comparison.comparable == 0)
            {
                continue;
            }

            std::cout << std::left << std::setw(23) << display_name(algorithm)
                      << std::right << std::setw(8) << comparison.comparable
                      << std::setw(9) << comparison.time_wins
                      << std::setw(9) << comparison.node_wins
                      << std::setw(9) << comparison.length_wins
                      << std::setw(9) << comparison.turn_wins
                      << '\n';
        }
    }

    void print_best_by_metric(const std::map<int, std::vector<Row>> &by_mapping)
    {
        std::map<std::string, int> fastest;
        std::map<std::string, int> fewest_nodes;
        std::map<std::string, int> shortest;
        std::map<std::string, int> fewest_turns;

        for (const auto &[_, rows] : by_mapping)
        {
            std::vector<Row> found;

            for (const Row &row : rows)
            {
                if (row.found)
                {
                    found.push_back(row);
                }
            }

            if (found.empty())
            {
                continue;
            }

            auto min_by = [&](auto getter)
            {
                return std::min_element(found.begin(), found.end(), [&](const Row &a, const Row &b)
                                        { return getter(a) < getter(b); })
                    ->algorithm;
            };

            ++fastest[min_by([](const Row &row)
                             { return row.wall_ns; })];
            ++fewest_nodes[min_by([](const Row &row)
                                  { return row.expanded_nodes; })];
            ++shortest[min_by([](const Row &row)
                              { return row.path_length; })];
            ++fewest_turns[min_by([](const Row &row)
                                  { return row.turns; })];
        }

        std::cout << "\nBest algorithm counts by mapping\n";
        std::cout << std::left << std::setw(23) << "algorithm"
                  << std::right << std::setw(10) << "fastest"
                  << std::setw(10) << "nodes"
                  << std::setw(10) << "shortest"
                  << std::setw(10) << "turns"
                  << '\n';

        std::map<std::string, bool> algorithms;

        for (const auto &[algorithm, _] : fastest)
            algorithms[algorithm] = true;
        for (const auto &[algorithm, _] : fewest_nodes)
            algorithms[algorithm] = true;
        for (const auto &[algorithm, _] : shortest)
            algorithms[algorithm] = true;
        for (const auto &[algorithm, _] : fewest_turns)
            algorithms[algorithm] = true;

        for (const auto &[algorithm, _] : algorithms)
        {
            std::cout << std::left << std::setw(23) << display_name(algorithm)
                      << std::right << std::setw(10) << fastest[algorithm]
                      << std::setw(10) << fewest_nodes[algorithm]
                      << std::setw(10) << shortest[algorithm]
                      << std::setw(10) << fewest_turns[algorithm]
                      << '\n';
        }
    }

    std::string most_wins(const std::map<std::string, int> &wins)
    {
        if (wins.empty())
        {
            return "n/a";
        }

        auto best = std::max_element(wins.begin(), wins.end(), [](const auto &a, const auto &b)
                                     { return a.second < b.second; });

        return display_name(best->first) + " (" + std::to_string(best->second) + ")";
    }

    void print_quick_read(const std::map<int, std::vector<Row>> &by_mapping)
    {
        std::map<std::string, int> fastest;
        std::map<std::string, int> fewest_nodes;
        std::map<std::string, int> shortest;
        std::map<std::string, int> fewest_turns;

        for (const auto &[_, rows] : by_mapping)
        {
            std::vector<Row> found;

            for (const Row &row : rows)
            {
                if (row.found)
                {
                    found.push_back(row);
                }
            }

            if (found.empty())
            {
                continue;
            }

            auto min_by = [&](auto getter)
            {
                return std::min_element(found.begin(), found.end(), [&](const Row &a, const Row &b)
                                        { return getter(a) < getter(b); })
                    ->algorithm;
            };

            ++fastest[min_by([](const Row &row)
                             { return row.wall_ns; })];
            ++fewest_nodes[min_by([](const Row &row)
                                  { return row.expanded_nodes; })];
            ++shortest[min_by([](const Row &row)
                              { return row.path_length; })];
            ++fewest_turns[min_by([](const Row &row)
                                  { return row.turns; })];
        }

        std::cout << "\nQuick read\n";
        std::cout << "- Fastest most often: " << most_wins(fastest) << '\n';
        std::cout << "- Fewest expanded nodes most often: " << most_wins(fewest_nodes) << '\n';
        std::cout << "- Shortest path most often: " << most_wins(shortest) << '\n';
        std::cout << "- Fewest turns most often: " << most_wins(fewest_turns) << '\n';
    }
}

int main(int argc, char *argv[])
{
    if (argc != 2)
    {
        std::cerr << "Usage: " << argv[0] << " <benchmark-results.csv>\n";
        return 1;
    }

    const std::string results_path = argv[1];
    std::vector<Row> rows = load_rows(results_path);

    if (rows.empty())
    {
        std::cerr << "No benchmark rows found in " << results_path << '\n';
        return 1;
    }

    std::cout << std::fixed << std::setprecision(3);
    std::cout << "Benchmark digest for " << results_path << "\n";
    std::cout << "Rows: " << rows.size() << "\n";

    std::map<std::string, Summary> summaries;
    std::map<int, std::vector<Row>> by_mapping;

    for (const Row &row : rows)
    {
        add_row(summaries[row.algorithm], row);
        by_mapping[row.mapping_id].push_back(row);
    }

    std::map<std::string, Comparison> comparisons;

    for (const auto &[_, mapping_rows] : by_mapping)
    {
        const Row *baseline = nullptr;

        for (const Row &row : mapping_rows)
        {
            if (row.algorithm == BASELINE && row.found)
            {
                baseline = &row;
                break;
            }
        }

        if (!baseline)
        {
            continue;
        }

        for (const Row &row : mapping_rows)
        {
            if (!row.found || row.algorithm == BASELINE)
            {
                continue;
            }

            Comparison &comparison = comparisons[row.algorithm];
            comparison.comparable += 1;
            comparison.time_wins += row.wall_ns < baseline->wall_ns ? 1 : 0;
            comparison.node_wins += row.expanded_nodes < baseline->expanded_nodes ? 1 : 0;
            comparison.length_wins += row.path_length < baseline->path_length ? 1 : 0;
            comparison.turn_wins += row.turns < baseline->turns ? 1 : 0;
            comparison.wall_ratio += ratio(row.wall_ns, baseline->wall_ns);
            comparison.cycles_ratio += ratio(row.cycles, baseline->cycles);
            comparison.expanded_ratio += ratio(row.expanded_nodes, baseline->expanded_nodes);
            comparison.length_ratio += ratio(row.path_length, baseline->path_length);
            comparison.stretch_ratio += ratio(row.stretch, baseline->stretch);
            comparison.turns_delta += row.turns - baseline->turns;
        }
    }

    print_quick_read(by_mapping);
    print_summary_table(summaries);
    print_comparison_table(comparisons);
    print_win_table(comparisons);
    print_best_by_metric(by_mapping);

    std::cout << "\nNotes: time/cycle metrics are noisy; trust trends over single mappings. ";
    std::cout << "Length and turns use the returned path after each variant's smoothing.\n";

    return 0;
}
