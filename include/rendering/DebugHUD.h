#pragma once

#include <SFML/Graphics.hpp>
#include "statemachine/RobotBrain.h"
#include "robot/Robot.h"
#include "perception/SensorArray.h"
#include <string>

class DebugHUD
{
public:
    DebugHUD(const std::string& fontPath);

    void draw(
        sf::RenderWindow& window,
        const Robot&       robot,
        const RobotBrain&  brain,
        const SensorArray& sensors,
        int                runNumber,
        int                collisionCount
    );

    bool isLoaded() const { return m_loaded; }

private:
    sf::Font m_font;
    bool     m_loaded;

    void drawPanel(sf::RenderWindow& window);
    std::string formatFloat(float v, int decimals = 2);
};