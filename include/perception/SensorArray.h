#pragma once

#include "core/OccupancyGrid.h"
#include "perception/RayCaster.h"
#include "perception/SensorReading.h"
#include <vector>
#include <SFML/System/Vector2.hpp>
#include <SFML/Graphics.hpp>

class SensorArray
{
public:
    // numRays: how many sensors around the robot
    // maxRange: how far each ray can see in pixels
    // noiseStdDev: standard deviation of gaussian noise in pixels
    SensorArray(int numRays = 16, float maxRange = 150.f, float noiseStdDev = 3.f);

    // Update all sensor readings from current robot position and heading
    void update(
        const OccupancyGrid& grid,
        sf::Vector2f position,
        float heading
    );

    // Draw sensor rays onto the window
    void draw(sf::RenderWindow& window) const;

    // Get all current readings
    const std::vector<SensorReading>& getReadings() const { return m_readings; }

    // Returns true if any sensor reads closer than threshold
    bool obstacleWithin(float threshold) const;

private:
    int   m_numRays;
    float m_maxRange;
    float m_noiseStdDev;

    RayCaster                  m_rayCaster;
    std::vector<SensorReading> m_readings;
    sf::Vector2f               m_position;  // cached for drawing
};