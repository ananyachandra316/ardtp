#pragma once

#include "core/OccupancyGrid.h"
#include "perception/SensorReading.h"
#include <vector>
#include <SFML/System/Vector2.hpp>

class RayCaster
{
public:
    // Cast a single ray from origin at given angle
    // Returns a SensorReading with distance to first wall hit
    SensorReading castRay(
        const OccupancyGrid& grid,
        sf::Vector2f origin,
        float angle,
        float maxRange
    ) const;
};