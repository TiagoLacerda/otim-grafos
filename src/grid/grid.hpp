#pragma once

#include <vector>

#include "../cell/cell.hpp"

template <typename T>
class Grid
{
public:
    const int n;
    const int m;

    Grid(int n, int m, const T &value);

    T &operator()(int i, int j);
    const T &operator()(int i, int j) const;

    T &operator[](int idx);
    const T &operator[](int idx) const;

    bool in_bounds(int i, int j) const;
    bool in_bounds(int idx) const;

    int to_index(int i, int j) const;
    Cell to_cell(int idx) const;

private:
    std::vector<T> data;
};

template <typename T>
Grid<T>::Grid(int n, int m, const T &value) : n(n), m(m)
{
    this->data = std::vector<T>(n * m, value);
}

template <typename T>
T &Grid<T>::operator()(int i, int j)
{
    return data[i * m + j];
}

template <typename T>
const T &Grid<T>::operator()(int i, int j) const
{
    return data[i * m + j];
}

template <typename T>
T &Grid<T>::operator[](int idx)
{
    return data[idx];
}

template <typename T>
const T &Grid<T>::operator[](int idx) const
{
    return data[idx];
}

template <typename T>
bool Grid<T>::in_bounds(int i, int j) const
{
    return i >= 0 && i < n && j >= 0 && j < m;
}

template <typename T>
bool Grid<T>::in_bounds(int idx) const
{
    return idx >= 0 && idx < n * m;
}

template <typename T>
int Grid<T>::to_index(int i, int j) const
{
    return i * m + j;
}

template <typename T>
Cell Grid<T>::to_cell(int idx) const
{
    return {idx / m, idx % m};
}
