#include "perception/SensorArray.h"
#include <SFML/Graphics.hpp>
#include <cmath>
#include <random>
#include <array>

static const float PI = 3.14159265f;

SensorArray::SensorArray(int numRays, float maxRange, float noiseStdDev)
    : m_numRays(numRays)
    , m_maxRange(maxRange)
    , m_noiseStdDev(noiseStdDev)
{
    m_readings.resize(m_numRays);
}

void SensorArray::update(
    const OccupancyGrid& grid,
    sf::Vector2f position,
    float heading)
{
    m_position = position;

    // Gaussian noise generator
    static std::default_random_engine rng(42);
    std::normal_distribution<float> noise(0.f, m_noiseStdDev);

    float angleStep = (2.f * PI) / m_numRays;

    for (int i = 0; i < m_numRays; ++i)
    {
        float angle = heading + i * angleStep;
        SensorReading reading = m_rayCaster.castRay(grid, position, angle, m_maxRange);

        // Add gaussian noise to the measured distance
        reading.distance = reading.trueDistance + noise(rng);
        if (reading.distance < 0.f) reading.distance = 0.f;

        m_readings[i] = reading;
    }
}

void SensorArray::draw(sf::RenderWindow& window) const
{
    for (const auto& reading : m_readings)
    {
        float endX = m_position.x + std::cos(reading.angle) * reading.distance;
        float endY = m_position.y + std::sin(reading.angle) * reading.distance;

        sf::Color rayColor = reading.hitWall
            ? sf::Color(255, 80, 80, 120)
            : sf::Color(80, 255, 80, 60);

        // SFML 3 vertex syntax
        std::array<sf::Vertex, 2> line;
        line[0].position = m_position;
        line[0].color    = rayColor;
        line[1].position = sf::Vector2f(endX, endY);
        line[1].color    = rayColor;
        window.draw(line.data(), 2, sf::PrimitiveType::Lines);

        if (reading.hitWall)
        {
            sf::CircleShape dot(2.f);
            dot.setOrigin(sf::Vector2f(2.f, 2.f));
            dot.setFillColor(sf::Color(255, 120, 120, 200));
            dot.setPosition(sf::Vector2f(endX, endY));
            window.draw(dot);
        }
    }
}

bool SensorArray::obstacleWithin(float threshold) const
{
    for (const auto& reading : m_readings)
        if (reading.hitWall && reading.distance < threshold)
            return true;
    return false;
}