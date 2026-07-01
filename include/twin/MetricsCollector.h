#pragma once
#include <string>
#include <chrono>

struct RunMetrics
{
    int   runNumber;
    bool  success;          // did robot reach goal?
    int   collisionCount;   // how many times obstacle detected ahead
    float pathLength;       // total distance travelled in pixels
    float straightLineDistance; // straight line from start to goal
    float pathEfficiency;   // straightLineDistance / pathLength (1.0 = perfect)
    float timeToTarget;     // seconds taken to reach goal
};

class MetricsCollector
{
public:
    MetricsCollector();

    // Call when a new run starts
    void startRun(int runNumber, float startX, float startY, float goalX, float goalY);

    // Call every frame while robot is moving
    void update(float x, float y, bool obstacleDetected);

    // Call when run ends (goal reached or timeout)
    void endRun(bool success);

    // Get the metrics for the last completed run
    RunMetrics getLastRunMetrics() const { return m_lastMetrics; }

    bool isRunActive() const { return m_runActive; }

private:
    bool  m_runActive;
    int   m_runNumber;
    float m_startX, m_startY;
    float m_goalX,  m_goalY;
    float m_pathLength;
    int   m_collisionCount;
    float m_lastX, m_lastY;
    float m_startTime;
    float m_elapsed;

    RunMetrics m_lastMetrics;
};