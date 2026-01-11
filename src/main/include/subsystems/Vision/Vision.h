#pragma once

#include "frc/smartdashboard/SmartDashboard.h"
#include <frc/geometry/Pose2d.h>
#include <frc/geometry/Pose3d.h>

#include "Constants.h"
#include "subsystems/Subsystem.h"
#include "subsystems/Vision/VisionReader.h"
#include "util/planners/Interpolator.h"
#include "subsystems/Drivetrain.h"


#include <networktables/NetworkTable.h>
#include <networktables/NetworkTableInstance.h>

const double REEF_R_VEL_LIMIT = 120.0; //degrees per second
// const double REEF_XY_VEL_LIMIT = 30.0; //inches per second
const double REEF_X_VEL_LIMIT = 100.0;//inches per second
const double REEF_Y_VEL_LIMIT = 70.0;//inches per second
const double X_REEF_GOAL = -10.254; //inches
const double Y_REEF_GOAL = 0.2; // inches

const double BARGE_R_VEL_LIMIT = 120.0; //degrees per second
const double BARGE_XY_VEL_LIMIT = 20.0; //inches per second
const double X_BARGE_GOAL = -25.0; //inches
const double Y_BARGE_GOAL = 1.575; // inches

const double CORAL_R_VEL_LIMIT = 120.0; //degrees per second
const double CORAL_XY_VEL_LIMIT = 60.0; //inches per second
const double X_CORAL_GOAL = -20.0; //inches
const double Y_CORAL_GOAL = 0.0; // inches

//real barge goal values
const double X_B_GOAL = -43.30;
const double Y_B_GOAL = 0.0;

// const double KX = 12.0; // KP gain for x dir // was 10.0
// const double KY = 12.0; // KP gain for y dir // was 10.0
const double KPSI = 2.0; // KP gain for heading

const double KX_REEF = 30.0;
const double KY_REEF = 30.0; // was 10.0

const double TAU_PSI = 0.3; // seconds -> time constant for yawTAG comp filter
const double TAU_XY = 0.3; // seconds -> time constant for xTAR and yTAR comp filter
const double CAM_DEL = 0.09; // seconds -> camera delay compensation
const double TAU_ROB = 0.15; // seconds -> time constant for estimated robot response
const double TAU_P = 0.15; // seconds

const double VEL_TAG_COMP = 1.0;//1.05; // -> velocity compensation factor which makes the estimated drivetrain velocity more accurate

class Vision : public Subsystem
{
public:
    void LocalReset(void) override;
    void Analyze() override;
    void UpdateDash() override;
    void Periodic() override{};
    void Stop() override{};

    void NoDriveControl();

    void ReefDriveControl(double *xdot, double *ydot, double *psidot, double XGOAL, double YGOAL, double XLIM, double YLIM);
    
    // barge and coralstation function names are switched 
    void BargeDriveControl(double *xdot, double *ydot, double *psidot, double XGOAL, double YGOAL, double XLIM, double YLIM);
    void CoralStationDriveControl(double *xdot, double *ydot, double *psidot, double XGOAL, double YGOAL, double XLIM, double YLIM);

    static Vision *GetInstance();

private:
    Vision();
    static Vision *m_instance;
    std::shared_ptr<nt::NetworkTable> m_visionTable;

    VisionReader *m_bottomCam;
    VisionReader *m_topCam;
    Vision2DUpdate m_reefVisionUpdate;
    Vision2DUpdate m_bargeAndCoralStationVisionUpdate;
    
    double LPF(double x, double y, double K, double TAU);
    
    std::pair<double, double> CAM2TAG(double x_CAM, double y_CAM, double yaw_TAG);
    std::pair<double, double> TAG2CAM(double x_TAG, double y_TAG, double yaw_TAG);
    
    double m_compfilt_yawTAG;
    double m_filt_gyroRate;
    double m_filt_camAng;

    double m_compfilt_xTAR;
    double m_filt_xdot;
    double m_filt_xTAR;
    double m_est_xdot;
    double m_last_xdotTAG;
    double m_last_compfilt_xTAR;
    double m_compfilt_xTARdot;

    double m_compfilt_yTAR;
    double m_filt_ydot;
    double m_filt_yTAR;
    double m_est_ydot;
    double m_last_ydotTAG;
    double m_last_compfilt_yTAR;
    double m_compfilt_yTARdot;

    double m_hasTarget;
    double m_last_hasTarget;
    double xTAR;
    double yTAR;
    double m_last_xTAR;
    double m_last_yTAR;

    double m_dist2Target;

    unsigned int m_persistence;
    
    Drivetrain *m_drivetrain;
};