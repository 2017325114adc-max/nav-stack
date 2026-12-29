#include "grid_map.hpp"
#include <cassert>

int main()
{
    GridMap normal(5, 5, 1.0, 0.0, 0.0);
    normal.addRay(1.5, 2.5, 3.5, 2.5);
    assert(normal.cells()[10] == -1);
    assert(normal.cells()[11] == 0 && normal.cells()[12] == 0);
    assert(normal.cells()[13] == 100 && normal.cells()[14] == -1);

    GridMap outside(5, 5, 1.0, 0.0, 0.0);
    outside.addRay(2.5, 1.5, -0.2, 1.5);
    assert(outside.cells()[5] == 0 && outside.cells()[6] == 0);
    assert(outside.cells()[7] == 0 && outside.cells()[8] == -1);
}