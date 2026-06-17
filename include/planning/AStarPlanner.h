#pragma once

#include "core/OccupancyGrid.h"
#include "planning/Waypoint.h"
#include <vector>

class AStarPlanner
{
public:
    // Returns a list of waypoints from start to goal.
    // Returns an empty vector if no path exists.
    std::vector<Waypoint> findPath(
        const OccupancyGrid& grid,
        Waypoint start,
        Waypoint goal
    );

private:
    // Heuristic: straight line distance between two cells
    float heuristic(int col1, int row1, int col2, int row2) const;
};