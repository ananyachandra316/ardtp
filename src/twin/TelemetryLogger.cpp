#include "twin/TelemetryLogger.h"
#include <iostream>
#include <numeric>
#include <cmath>

TelemetryLogger::TelemetryLogger(const std::string& outputPath)
    : m_outputPath(outputPath)
{
}

void TelemetryLogger::init()
{
    m_file.open(m_outputPath);
    if (!m_file.is_open())
    {
        std::cerr << "Failed to open log file: " << m_outputPath << std::endl;
        return;
    }

    // CSV header
    m_file << "run_number,success,collision_count,path_length,"
           << "straight_line_distance,path_efficiency,time_to_target\n";
}

void TelemetryLogger::logRun(const RunMetrics& m)
{
    if (!m_file.is_open()) return;

    m_file << m.runNumber       << ","
           << (m.success ? 1 : 0) << ","
           << m.collisionCount  << ","
           << m.pathLength      << ","
           << m.straightLineDistance << ","
           << m.pathEfficiency  << ","
           << m.timeToTarget    << "\n";

    m_file.flush();
}

void TelemetryLogger::writeSummary(const std::vector<RunMetrics>& allRuns)
{
    if (allRuns.empty()) return;

    int successes = 0;
    float totalEfficiency = 0.f;
    float totalTime = 0.f;
    int totalCollisions = 0;

    for (const auto& r : allRuns)
    {
        if (r.success) successes++;
        totalEfficiency  += r.pathEfficiency;
        totalTime        += r.timeToTarget;
        totalCollisions  += r.collisionCount;
    }

    int n = static_cast<int>(allRuns.size());

    m_file << "\nSUMMARY\n";
    m_file << "total_runs,"        << n << "\n";
    m_file << "success_rate,"      << (float)successes / n << "\n";
    m_file << "avg_efficiency,"    << totalEfficiency / n << "\n";
    m_file << "avg_time,"          << totalTime / n << "\n";
    m_file << "avg_collisions,"    << (float)totalCollisions / n << "\n";

    std::cout << "\n=== SIMULATION SUMMARY ===" << std::endl;
    std::cout << "Runs:          " << n << std::endl;
    std::cout << "Success rate:  " << (float)successes / n * 100.f << "%" << std::endl;
    std::cout << "Avg efficiency:" << totalEfficiency / n << std::endl;
    std::cout << "Avg time:      " << totalTime / n << "s" << std::endl;
    std::cout << "Avg collisions:" << (float)totalCollisions / n << std::endl;
}

void TelemetryLogger::close()
{
    if (m_file.is_open())
        m_file.close();
}