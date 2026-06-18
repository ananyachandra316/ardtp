#pragma once

struct SensorReading
{
    float angle;      // angle of this ray in radians (world space)
    float distance;   // measured distance in pixels (with noise)
    float trueDistance; // ground truth distance without noise
    bool  hitWall;    // did the ray hit a wall?
};