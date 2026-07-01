#pragma once
#include "twin/MetricsCollector.h"
#include <string>
#include <fstream>
#include <vector>

class TelemetryLogger
{
public:
    TelemetryLogger(const std::string& outputPath);

    // Write CSV header
    void init();

    // Log one completed run
    void logRun(const RunMetrics& metrics);

    // Write summary statistics at the end
    void writeSummary(const std::vector<RunMetrics>& allRuns);

    void close();

private:
    std::string   m_outputPath;
    std::ofstream m_file;
};