#pragma once

#include <vector>

struct Cell
{
    int i;
    int j;
};

bool operator==(Cell a, Cell b);
bool operator!=(Cell a, Cell b);
