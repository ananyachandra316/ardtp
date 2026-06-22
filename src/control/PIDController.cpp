#include "control/PIDController.h"

PIDController::PIDController(float Kp, float Ki, float Kd)
    : m_Kp(Kp)
    , m_Ki(Ki)
    , m_Kd(Kd)
    , m_integral(0.f)
    , m_previousError(0.f)
    , m_firstUpdate(true)
{
}

float PIDController::update(float error, float dt)
{
    // Accumulate integral
    m_integral += error * dt;

    // Clamp integral to prevent windup
    // (windup = integral grows so large it causes huge overcorrection)
    if (m_integral >  1.f) m_integral =  1.f;
    if (m_integral < -1.f) m_integral = -1.f;

    // Derivative — rate of change of error
    float derivative = 0.f;
    if (!m_firstUpdate && dt > 0.f)
        derivative = (error - m_previousError) / dt;

    m_previousError = error;
    m_firstUpdate   = false;

    return (m_Kp * error) + (m_Ki * m_integral) + (m_Kd * derivative);
}

void PIDController::reset()
{
    m_integral      = 0.f;
    m_previousError = 0.f;
    m_firstUpdate   = true;
}

void PIDController::setGains(float Kp, float Ki, float Kd)
{
    m_Kp = Kp;
    m_Ki = Ki;
    m_Kd = Kd;
    reset();
}