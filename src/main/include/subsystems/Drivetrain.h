#pragma once

#include <frc/ADXRS450_Gyro.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include <cmath>

#include "Constants.h"
#include "subsystems/Subsystem.h"
#include "util/MathUtil.h"
#include "util/control/CommandModel.h"
#include "subsystems/SwerveModule.h"
#include <networktables/NetworkTable.h>
#include <networktables/NetworkTableInstance.h>

// Measured in inches, used in code as inches
// Point 1 coordinates:
const double P1X = (26.75);
const double P1Y = (26.75);
// Point 2 coordinates:
const double P2X = (2.75);
const double P2Y = (26.75);
// Point 3 coordinates:
const double P3X = (2.75);
const double P3Y = (2.75);
// Point 4 coordinates:
const double P4X = (26.75);
const double P4Y = (2.75);
// Center coordinates (from bottom left corner):
const double CX = (14.75);
const double CY = (14.75);
// Offset of theta for each module

// * Drive pinion on LEFT side
const double P1Offset = -132.275;//55.283; // 180.0
const double P2Offset = 125.508 + 180.0;//132.539;
const double P3Offset = -124.365 + 180.0;//55.986;
const double P4Offset = -90.879 + 180.0; //88.418;
const double PStart = 0.0;

const double GYRO_MAX_VEL = 360.0; // degrees per second

const double R_kV = 5.0;
const double R_kR = 1.0;
const double R_TAU = 0.075;
const double R_FF = 0.0;

class Drivetrain : public Subsystem
{

private:
    Drivetrain();

    static Drivetrain *m_drivetrain;

    SwerveModule *m_frontLeftModule;
    SwerveModule *m_frontRightModule;
    SwerveModule *m_backLeftModule;
    SwerveModule *m_backRightModule;

    frc::ADXRS450_Gyro *m_gyro;

    CommandModel *m_commandModel;

    double m_gyroReading;
    double m_gyroVel;
    double m_gyroLastReading;
    bool m_zeroVelDebugMode;
    bool m_gyroEnabled;
    double m_gyro_offset;

    // gyro stuff
    double m_r_vCmd;
    double m_r_vErr;
    double m_r_vErrIntegrator;
    double m_r_cmd;
    double m_r_ff;

    // array with goal swerve angles and velocities
    double m_swerveModuleGoalStates[8];
    // array with actual swerve angles and velocities
    double m_swerveModuleActualStates[8];

    double m_targetXdot;
    double m_targetYdot;
    double m_targetPsidot;

    bool m_isAutonomous;

public:
    static Drivetrain *GetInstance();

    std::shared_ptr<nt::NetworkTable> m_drivetrainTable;


    void LocalReset(void) override;
    void Stop(void) override;
    void UpdateDash(void) override;
    
    void SetChassisSpeeds(double xdot, double ydot, double psidot);

   
    void GetChassisSpeeds(double &xdot, double &ydot, double &psidot);
    
    void Periodic(void) override;
    void Analyze(void) override;

    void GyroReset();
    void SetGyroHeading(double p_offset);
    double GetGyroReading();
    double GetGyroVel();
    void SetZeroVelDebugModeOn();
    void SetZeroVelDebugModeOff();

    void SwerveKinematics(double xdot, double ydot, double psidot,
                          double &v1c, double &v2c, double &v3c, double &v4c,
                          double &t1c, double &t2c, double &t3c, double &t4c);
    void ToFieldCoordinates(double *xdot, double *ydot);
    void EnableGyro(); 
    void DisableGyro();
    double GetGyroWrappedAngle();
    void SetAutonomous(bool isAuto);
};
