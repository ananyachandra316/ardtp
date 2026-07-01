#include "rendering/DebugHUD.h"
#include <sstream>
#include <iostream>
#include <iomanip>
#include <cmath>

DebugHUD::DebugHUD(const std::string& fontPath)
    : m_loaded(false)
{
    if (m_font.openFromFile(fontPath))
    {
        m_loaded = true;
        std::cout << "Font loaded: " << fontPath << std::endl;
    }
    else
    {
        std::cout << "Failed to load font: " << fontPath << std::endl;
    }
}

std::string DebugHUD::formatFloat(float v, int decimals)
{
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(decimals) << v;
    return ss.str();
}

void DebugHUD::draw(
    sf::RenderWindow& window,
    const Robot&       robot,
    const RobotBrain&  brain,
    const SensorArray& sensors,
    int                runNumber,
    int                collisionCount)
{
    if (!m_loaded) return;

    // Semi-transparent dark panel background
    sf::RectangleShape panel(sf::Vector2f(200.f, 220.f));
    panel.setPosition(sf::Vector2f(8.f, 8.f));
    panel.setFillColor(sf::Color(0, 0, 0, 180));
    panel.setOutlineColor(sf::Color(100, 100, 100, 200));
    panel.setOutlineThickness(1.f);
    window.draw(panel);

    // Build display lines
    auto pos     = robot.getPosition();
    auto heading = robot.getHeading() * 180.f / 3.14159f;

    // Find closest sensor reading
    float minDist = 9999.f;
    for (const auto& r : sensors.getReadings())
        if (r.hitWall && r.distance < minDist)
            minDist = r.distance;

    std::vector<std::pair<std::string, std::string>> lines = {
        {"STATE",    stateToString(brain.getState())},
        {"RUN",      std::to_string(runNumber)},
        {"",         ""},
        {"POS X",    formatFloat(pos.x)},
        {"POS Y",    formatFloat(pos.y)},
        {"HEADING",  formatFloat(heading) + " deg"},
        {"",         ""},
        {"SENSOR",   minDist < 9999.f ? formatFloat(minDist) + " px" : "clear"},
        {"COLLIDE",  std::to_string(collisionCount)},
    };

    float y = 18.f;
    for (const auto& [label, value] : lines)
    {
        if (label.empty()) { y += 6.f; continue; }

        sf::Text labelText(m_font, label, 10);
        labelText.setFillColor(sf::Color(150, 150, 150));
        labelText.setPosition(sf::Vector2f(16.f, y));
        window.draw(labelText);

        sf::Text valueText(m_font, value, 10);

        // Color code the state
        if (label == "STATE")
        {
            auto state = brain.getState();
            if (state == RobotState::Navigate)
                valueText.setFillColor(sf::Color(100, 220, 100));
            else if (state == RobotState::AvoidObstacle)
                valueText.setFillColor(sf::Color(255, 140, 0));
            else if (state == RobotState::Replan)
                valueText.setFillColor(sf::Color(100, 180, 255));
            else if (state == RobotState::TargetReached)
                valueText.setFillColor(sf::Color(255, 220, 50));
            else
                valueText.setFillColor(sf::Color(200, 200, 200));
        }
        else
        {
            valueText.setFillColor(sf::Color(220, 220, 220));
        }

        valueText.setPosition(sf::Vector2f(100.f, y));
        window.draw(valueText);

        y += 20.f;
    }
}