#pragma once

#include "core/OccupancyGrid.h"
#include "core/DynamicObstacle.h"
#include "perception/RayCaster.h"
#include "perception/SensorReading.h"
#include <vector>
#include <SFML/Graphics.hpp>

class SensorArray
{
public:
    SensorArray(int numRays = 16, float maxRange = 150.f, float noiseStdDev = 3.f);

    void update(
        const OccupancyGrid& grid,
        const std::vector<DynamicObstacle>& dynObstacles,
        sf::Vector2f position,
        float heading
    );

    void draw(sf::RenderWindow& window) const;

    const std::vector<SensorReading>& getReadings() const { return m_readings; }
    bool obstacleWithin(float threshold) const;

private:
    int   m_numRays;
    float m_maxRange;
    float m_noiseStdDev;

    RayCaster                  m_rayCaster;
    std::vector<SensorReading> m_readings;
    sf::Vector2f               m_position;
};