#include <SFML/Graphics.hpp>
#include <iostream>
#include "core/OccupancyGrid.h"
#include "core/DynamicObstacle.h"
#include "robot/Robot.h"
#include "planning/AStarPlanner.h"
#include "planning/Waypoint.h"
#include "perception/SensorArray.h"
#include "statemachine/RobotBrain.h"
#include "twin/MetricsCollector.h"
#include "twin/TelemetryLogger.h"
#include <vector>
#include "rendering/DebugHUD.h"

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
    DebugHUD hud("../assets/fonts/Roboto.ttf");

    MetricsCollector metrics;
    TelemetryLogger  logger("../output/reports/simulation_report.csv");
    logger.init();

    std::vector<RunMetrics> allRuns;
    int runNumber = 0;

    std::vector<DynamicObstacle> dynObstacles;
    dynObstacles.emplace_back(200.f, 150.f,  60.f,  40.f, CELL_SIZE);
    dynObstacles.emplace_back(500.f, 300.f, -50.f,  70.f, CELL_SIZE);
    dynObstacles.emplace_back(350.f, 100.f,  80.f, -60.f, CELL_SIZE);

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

                    // Start tracking this run
                    runNumber++;
                    auto goalPixel = grid.cellToPixel(goal.col, goal.row);
                    metrics.startRun(
                        runNumber,
                        robot.getPosition().x, robot.getPosition().y,
                        goalPixel.x, goalPixel.y
                    );
                }
            }
        }

        // --- UPDATE DYNAMIC OBSTACLES ---
        for (auto& obs : dynObstacles)
            obs.update(dt, grid);

        // --- UPDATE ---
        sensors.update(grid, dynObstacles, robot.getPosition(), robot.getHeading());

        // Read collision flag BEFORE brain.update() resets it
        bool newCollision = brain.justEnteredAvoid();
        
        brain.update(robot, sensors, grid, dt);
        robot.update(dt);

        // --- METRICS UPDATE ---
        if (metrics.isRunActive())
        {
            metrics.update(robot.getPosition().x, robot.getPosition().y, false);

            if (brain.isGoalReached())
            {
                metrics.endRun(true);
                RunMetrics r = metrics.getLastRunMetrics();
                r.collisionCount = brain.getCollisionCount();
                brain.resetCollisionCount();
                allRuns.push_back(r);
                logger.logRun(r);

                std::cout << "Run " << r.runNumber
                        << " | Success: " << r.success
                        << " | Collisions: " << r.collisionCount
                        << " | Efficiency: " << r.pathEfficiency
                        << " | Time: " << r.timeToTarget << "s" << std::endl;
            }
        }

        // --- RENDER ---
        window.clear(sf::Color(30, 30, 30));

        for (int row = 0; row < ROWS; ++row)
        {
            for (int col = 0; col < COLS; ++col)
            {
                bool isDynamic = false;
                for (const auto& obs : dynObstacles)
                {
                    auto obsCell = grid.pixelToCell(obs.getPosition().x, obs.getPosition().y);
                    if (obsCell.x == col && obsCell.y == row)
                    {
                        isDynamic = true;
                        break;
                    }
                }

                cellShape.setPosition(sf::Vector2f(col * CELL_SIZE, row * CELL_SIZE));

                if (isDynamic)
                    cellShape.setFillColor(sf::Color(50, 50, 50));
                else if (grid.getCell(col, row) == OccupancyGrid::Cell::Occupied)
                    cellShape.setFillColor(sf::Color(200, 80, 80));
                else
                    cellShape.setFillColor(sf::Color(50, 50, 50));

                window.draw(cellShape);
            }
        }

        sensors.draw(window);

        for (auto& obs : dynObstacles)
            obs.draw(window);

        if (hasGoal)
        {
            sf::CircleShape goalMarker(8.f);
            goalMarker.setOrigin(sf::Vector2f(8.f, 8.f));
            goalMarker.setFillColor(sf::Color(255, 200, 50));
            goalMarker.setPosition(grid.cellToPixel(goal.col, goal.row));
            window.draw(goalMarker);
        }

        robot.draw(window);
        hud.draw(window, robot, brain, sensors, runNumber, brain.getCollisionCount());
        window.display();
    }

    // Write summary when window closes
    if (!allRuns.empty())
    {
        logger.writeSummary(allRuns);
        logger.close();
        std::cout << "Report saved to output/reports/simulation_report.csv" << std::endl;
    }

    return 0;
}