#pragma once

#include "util/MathUtil.h"
#include "Math.h"
#include "Constants.h"
#include "subsystems/Subsystem.h"
#include "subsystems/Joystick.h"

#include "frc/DataLogManager.h"
#include "wpi/DataLog.h"

#include "rev/SparkMax.h"
#include "rev/SparkBase.h"

#include "ctre/phoenix6/TalonFX.hpp"
#include "ctre/phoenix6/CANcoder.hpp"

#include "iostream"

#include <networktables/NetworkTable.h>
#include <networktables/NetworkTableInstance.h>

class Climber : public Subsystem
{
private:
    Climber();
    static Climber *m_climber;

    Joystick *m_userInput;

    // rev::spark::SparkMax *m_motor;
    ctre::phoenix6::hardware::TalonFX *m_climberFalcon;

    std::shared_ptr<nt::NetworkTable> m_climberTable;

    double m_loopCountsAtStallCurrent;
    double m_motorCurrent;
    // double m_motorVelocity;
    double m_climberCmd;
    double m_climberVelCmd;
    double m_climberCurVel;
    double m_climberGoalPos;
    double m_climberCurPos;
    double m_climberPosCmd;
    double m_climberPosErr;
    double m_climberVelErr;
    double m_climberErrInt;
    double m_loopCountsAtStallCurrentClimb;
    double m_rateLim;
    double m_delta;
    const double CLIMBER_LIM = 0.25;
    const double KR = 100.0 * 360.0 / 225.0;
    const double KV = 5.0;
    const double KP = 2.0;
    const double TAU = 0.056;

    const double CLIMB_UP_CMD = 0.0;
    const double CLIMB_DOWN_CMD = -143.0;
    const double MAINTAIN_CMD = -1.0;
    const double MAX_LOOPCOUNTS_UP = 5.0;
    const double MAX_LOOPCOUNTS_DOWN = 5.0;
    const double STALL_CURRENT_UP = 15.0;
    const double STALL_CURRENT_DOWN = 15.0;

    const bool CLIMBER_CURRENT_LIMIT = true;
    const units::current::ampere_t CLIMBER_STATOR_CURRENT_LIMIT = 5.0_A;

    bool m_stalledOnce;

    bool m_maintainMode;
    bool m_climberOn;

public:
    void Climb();
    static Climber *GetInstance();

    void ClimbUp(void);
    void ClimbDown(void);
    void ClimberIdle(void);
    void ClimberCal(void);

    void ClimberOn(void) { m_climberOn = true; };
    void ClimberOff(void) { m_climberOn = false; };

    void LocalReset(void) override;
    void Stop(void) override;
    void UpdateDash(void) override;
    void Periodic(void) override;
    void Analyze(void) override;
    void StartingConfig();
};