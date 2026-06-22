#pragma once

class PIDController
{
public:
    // Kp = proportional gain
    // Ki = integral gain  
    // Kd = derivative gain
    PIDController(float Kp, float Ki, float Kd);

    // Call every frame with current error and delta time
    // Returns the correction output
    float update(float error, float dt);

    // Reset accumulated state
    void reset();

    // Tune gains at runtime
    void setGains(float Kp, float Ki, float Kd);

private:
    float m_Kp, m_Ki, m_Kd;
    float m_integral;
    float m_previousError;
    bool  m_firstUpdate;
};