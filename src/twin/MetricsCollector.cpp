#include "twin/MetricsCollector.h"
#include <cmath>
#include <SFML/System.hpp>

static sf::Clock g_clock;

MetricsCollector::MetricsCollector()
    : m_runActive(false)
    , m_runNumber(0)
    , m_startX(0), m_startY(0)
    , m_goalX(0),  m_goalY(0)
    , m_pathLength(0)
    , m_collisionCount(0)
    , m_lastX(0), m_lastY(0)
    , m_startTime(0)
    , m_elapsed(0)
{
}

void MetricsCollector::startRun(int runNumber, float startX, float startY, float goalX, float goalY)
{
    m_runActive      = true;
    m_runNumber      = runNumber;
    m_startX         = startX;
    m_startY         = startY;
    m_goalX          = goalX;
    m_goalY          = goalY;
    m_pathLength     = 0.f;
    m_collisionCount = 0;
    m_lastX          = startX;
    m_lastY          = startY;
    m_startTime      = g_clock.getElapsedTime().asSeconds();
}

void MetricsCollector::update(float x, float y, bool obstacleDetected)
{
    if (!m_runActive) return;

    // Accumulate path length
    float dx = x - m_lastX;
    float dy = y - m_lastY;
    m_pathLength += std::sqrt(dx * dx + dy * dy);
    m_lastX = x;
    m_lastY = y;

    if (obstacleDetected)
        m_collisionCount++;

    m_elapsed = g_clock.getElapsedTime().asSeconds() - m_startTime;
}

void MetricsCollector::endRun(bool success)
{
    if (!m_runActive) return;
    m_runActive = false;

    float dx = m_goalX - m_startX;
    float dy = m_goalY - m_startY;
    float straightLine = std::sqrt(dx * dx + dy * dy);

    float efficiency = 0.f;
    if (m_pathLength > 0.f)
        efficiency = straightLine / m_pathLength;

    m_lastMetrics = {
        m_runNumber,
        success,
        m_collisionCount,
        m_pathLength,
        straightLine,
        efficiency,
        m_elapsed
    };
}