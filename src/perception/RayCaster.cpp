#include "perception/RayCaster.h"
#include <cmath>

SensorReading RayCaster::castRay(
    const OccupancyGrid& grid,
    const std::vector<DynamicObstacle>& dynObstacles,
    sf::Vector2f origin,
    float angle,
    float maxRange) const
{
    float stepSize = grid.getCellSize() * 0.5f;
    float dx = std::cos(angle) * stepSize;
    float dy = std::sin(angle) * stepSize;

    float x = origin.x;
    float y = origin.y;
    float distanceTravelled = 0.f;

    while (distanceTravelled < maxRange)
    {
        x += dx;
        y += dy;
        distanceTravelled += stepSize;

        // Check static grid
        auto cell = grid.pixelToCell(x, y);
        if (!grid.inBounds(cell.x, cell.y))
            return {angle, distanceTravelled, distanceTravelled, true};

        if (grid.getCell(cell.x, cell.y) == OccupancyGrid::Cell::Occupied)
            return {angle, distanceTravelled, distanceTravelled, true};

        // Check dynamic obstacles
        for (const auto& obs : dynObstacles)
        {
            sf::Vector2f obsPos = obs.getPosition();
            float obsCell = grid.getCellSize();
            if (std::abs(x - obsPos.x) < obsCell * 0.5f &&
                std::abs(y - obsPos.y) < obsCell * 0.5f)
                return {angle, distanceTravelled, distanceTravelled, true};
        }
    }

    return {angle, maxRange, maxRange, false};
}