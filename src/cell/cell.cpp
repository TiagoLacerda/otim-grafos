#include "cell.hpp"

bool operator==(Cell a, Cell b)
{
    return a.i == b.i && a.j == b.j;
}

bool operator!=(Cell a, Cell b)
{
    return !(a == b);
}
