#include "Subsystems/Subsystem.h"


// Check if a motor is stalled
/**
 * @brief checks if the motor is stalled
 *
 * @param motorCurrent this is the actual motor current
 * @param stallCurrent this is the current you want the motor to stall at
 * @param maxLoopCounts this is the max amount of loop counts that you want the motor to run for after stall
 */
bool Subsystem::IsMotorStalled(double motorCurrent, double stallCurrent, double maxLoopCounts, double *loopCountsAtStallCurrent)
{
    if (motorCurrent >= stallCurrent)
    {
        // Increment to count how long the motor has stalled for
        *loopCountsAtStallCurrent += 1.0;
    }
    else
    {
        *loopCountsAtStallCurrent = 0.0;
    }
    // Check if the motor has actually stalled for a certain amount of time
    if (*loopCountsAtStallCurrent >= maxLoopCounts)
    {
        return true;
    }
    else
    {
        return false;
    }
}

bool Subsystem::IsMotorStalledVel(double motorVelocity, double motorGoalVelocity, double stopError, double maxLoopCounts)
{
    if (fabs(motorVelocity - motorGoalVelocity) >= stopError)
    {
        // Increment to count how long the motor has stalled for
        m_loopCountsAtStallVel += 1.0;
    }
    else
    {
        m_loopCountsAtStallVel = 0.0;
    }
    // Check if the motor has actually stalled for a certain amount of time
    if (m_loopCountsAtStallVel >= maxLoopCounts)
    {
        return true;
    }
    else
    {
        return false;
    }
}