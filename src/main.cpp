#include <SFML/Graphics.hpp>
#include <SFML/Graphics/Font.hpp>
#include <iostream>
#include "core/OccupancyGrid.h"
#include "robot/Robot.h"
#include "planning/AStarPlanner.h"
#include "planning/Waypoint.h"
#include "perception/SensorArray.h"
#include "statemachine/RobotBrain.h"

int main()
{
    const int   COLS      = 40;
    const int   ROWS      = 30;
    const float CELL_SIZE = 20.f;
    const float WINDOW_W  = COLS * CELL_SIZE;
    const float WINDOW_H  = ROWS * CELL_SIZE;

    sf::RenderWindow window(
        sf::VideoMode({static_cast<unsigned int>(WINDOW_W),
                       static_cast<unsigned int>(WINDOW_H)}),
        "ARDTP - Autonomous Robotics Digital Twin Platform"
    );
    window.setFramerateLimit(60);

    OccupancyGrid grid(COLS, ROWS, CELL_SIZE);
    Robot         robot(WINDOW_W / 2.f, WINDOW_H / 2.f);
    SensorArray   sensors(16, 150.f, 3.f);
    RobotBrain    brain;

    Waypoint goal{-1, -1};
    bool hasGoal = false;

    sf::RectangleShape cellShape(sf::Vector2f(CELL_SIZE - 1.f, CELL_SIZE - 1.f));
    sf::Clock clock;

    while (window.isOpen())
    {
        float dt = clock.restart().asSeconds();

        // --- EVENTS ---
        while (const std::optional event = window.pollEvent())
        {
            if (event->is<sf::Event::Closed>())
                window.close();

            if (const auto* keyPressed = event->getIf<sf::Event::KeyPressed>())
                if (keyPressed->code == sf::Keyboard::Key::Escape)
                    window.close();

            if (const auto* mouseButton = event->getIf<sf::Event::MouseButtonPressed>())
            {
                auto cell = grid.pixelToCell(
                    static_cast<float>(mouseButton->position.x),
                    static_cast<float>(mouseButton->position.y)
                );

                if (mouseButton->button == sf::Mouse::Button::Left)
                {
                    if (brain.isGoalReached() || !hasGoal)
                        grid.toggleCell(cell.x, cell.y);
                }

                if (mouseButton->button == sf::Mouse::Button::Right)
                {
                    goal    = {cell.x, cell.y};
                    hasGoal = true;
                    brain.setGoal(goal, robot, grid);
                }
            }
        }

        // --- UPDATE ---
        sensors.update(grid, robot.getPosition(), robot.getHeading());
        brain.update(robot, sensors, grid, dt);
        robot.update(dt);

        // --- RENDER ---
        window.clear(sf::Color(30, 30, 30));

        // Draw grid
        for (int row = 0; row < ROWS; ++row)
        {
            for (int col = 0; col < COLS; ++col)
            {
                cellShape.setPosition(sf::Vector2f(col * CELL_SIZE, row * CELL_SIZE));
                if (grid.getCell(col, row) == OccupancyGrid::Cell::Occupied)
                    cellShape.setFillColor(sf::Color(200, 80, 80));
                else
                    cellShape.setFillColor(sf::Color(50, 50, 50));
                window.draw(cellShape);
            }
        }

        // Draw sensors
        sensors.draw(window);

        // Draw goal marker
        if (hasGoal)
        {
            sf::CircleShape goalMarker(8.f);
            goalMarker.setOrigin(sf::Vector2f(8.f, 8.f));
            goalMarker.setFillColor(sf::Color(255, 200, 50));
            goalMarker.setPosition(grid.cellToPixel(goal.col, goal.row));
            window.draw(goalMarker);
        }

        // Draw robot
        robot.draw(window);

        // Draw state label in top left
        // (text rendering requires a font — we'll add the debug dashboard properly in Phase 4)
        window.display();
    }

    return 0;
}