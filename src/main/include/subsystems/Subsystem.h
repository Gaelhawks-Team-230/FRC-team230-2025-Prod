#pragma once
#include <cmath>

/**
 * @class Subsystem
 * @brief This class represents a subsystem of a robot.
 *
 * A subsystem can be any part of a robot that can be controlled or monitored.
 */
class Subsystem
{
public:
    /**
     * @brief Method to set the starting configuration of the subsystem.
     */
    void StartingConfig();

    /**
     * @brief Analyzes sensor, motor, and other data.
     *
     * This method should be overridden by subclasses to implement specific behavior.
     */
    virtual void Analyze() = 0;

    /**
     * @brief Perform any actions that are necessary for the subsystem. Sends motor cmds, etc.
     *
     */
    virtual void Periodic() = 0;

    /**
     * @brief Reset the subsystem to its local default state.
     */
    virtual void LocalReset() = 0;

    /**
     * @brief Stop all operations of the subsystem.
     */
    virtual void Stop() = 0;

    /**
     * @brief Update the dashboard.
     *
     */
    virtual void UpdateDash() = 0;

protected:
    /**
     * @brief checks if the actual motor current is greater than the stall current for a certain amount of loop counts
     * 
     * @param motorCurrent actual motor current
     * @param stallCurrent current you want the moto to stall at
     * @param maxLoopCounts amount of loop counts you want the motor to run at stall before returning true or false
     * @return true 
     * @return false 
     */
    bool IsMotorStalled(double motorCurrent, double stallCurrent, double maxLoopCounts, double *loopCountsAtStallCurrent);
    bool IsMotorStalledVel(double motorVelocity, double motorGoalVelocity, double stopError, double maxLoopCounts);
private:
    double m_loopCountsAtStallVel = 0.0;
};