#pragma once

#include <frc/DigitalInput.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include <frc/DutyCycle.h>

// #include "ctre/phoenix/motorcontrol/can/WPI_TalonFX.h"
#include "ctre/phoenix6/TalonFX.hpp"
#include "ctre/phoenix6/CANcoder.hpp"
// #include "ctre/phoenix/sensors/CANCoder.h"
#include "subsystems/Joystick.h"

#include <cmath>

#include "Constants.h"
#include "util/MathUtil.h"
#include "units/angular_velocity.h"
#include "units/angle.h"

#include <networktables/NetworkTable.h>
#include <networktables/NetworkTableInstance.h>

#include "frc/DataLogManager.h"
#include "wpi/DataLog.h"

const double STEER_kP = 10.0;
const double STEER_kV = 10.0;
const double STEER_kR = 1830.0;
const double STEER_TAU = 0.05;

const double DRIVE_kV = 10.0;
const double DRIVE_kR = 205.0;//196.0;
const double DRIVE_TAU = 0.07;//0.06;
const double kAV = 0.0185;

const double COUNTS_100MS = 1.0 / 100.0;
const double MILLISECONDS_SEC = 100.0 / 0.1;
const double REV_COUNTS = 1.0 / 2048.0;
const double RAD_REV = 2.0 * M_PI;
const double WHEEL_CIRCUMFERENCE = 1.95;
const double GEAR_RATIO = 1.0 / 6.12;

const double DRIVE_DEADBAND = 0.001;
const double STEER_DEADBAND = 0.001;

const bool DRIVE_CURRENT_LIMIT = false;
const units::current::ampere_t DRIVE_STATOR_CURRENT_LIMIT = 250.0_A;

using namespace std;


class SwerveModule
{

public:
    SwerveModule(unsigned int steerFalconID, unsigned int driveFalconID, unsigned int absoluteEncoderID, unsigned int swerveID, double steerOffset);
    void LocalReset();
    void UpdateDash();
    void Analyze();
    void Stop();
    void StartingConfig();
    

    void SetDriveCmd(double cmd);
    void SetSteerCmd(double cmd);
    
    void DriveControl(double vel, double angle, bool testMode = false);

    double GetDriveVel() { return m_driveVel; };
    double GetSteerEncoderAbsolutePosition() { return m_steerEncoderPosition; };
    double GetVelocityScaleFactor() { return RAD_REV * WHEEL_CIRCUMFERENCE * GEAR_RATIO; };

private:
    unsigned int m_moduleID;
    ctre::phoenix6::hardware::TalonFX *m_steer;
    ctre::phoenix6::hardware::TalonFX *m_drive;
    ctre::phoenix6::hardware::CANcoder *m_steerEncoder; 
    Joystick *m_userInput;

    wpi::log::DoubleArrayLogEntry m_DoubleLog;

    std::shared_ptr<nt::NetworkTable> m_moduleTable;


    double m_driveVel;
    double m_driveMotorVel;
    double m_driveMotorPosition;

    double m_steerEncoderRawPosition;
    double m_steerMotorVel;
    double m_steerEncoderPosition;
    double m_steerEncoderVel;
    double m_steerOffset;

    double m_steer_pErr;
    double m_steer_vCmd;
    double m_steer_vErr;
    double m_steer_vErrIntegrator;
    double m_steer_cmd;

    bool m_rev;

    double m_drive_pErr;
    double m_drive_vCmd;
    double m_drive_vErr;
    double m_drive_vErrIntegrator;
    double m_drive_cmd;
};
