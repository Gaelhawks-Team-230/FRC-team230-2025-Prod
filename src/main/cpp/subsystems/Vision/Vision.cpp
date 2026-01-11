#include "subsystems/Vision/Vision.h"

/**
 * @brief Get instance of AprilTag2DVision
 *
 * @return AprilTag2DVision*
 */
Vision *Vision::GetInstance()
{
    if (m_instance == nullptr)
    {
        m_instance = new Vision();
    }
    return m_instance;
}
/**
 * @brief Construct a new April Tag Camera object
 *
 */
Vision::Vision()
{
    m_drivetrain = Drivetrain::GetInstance();
    m_bottomCam = new VisionReader(0.0, 0.0, "230_Bottom");
    m_bottomCam->SetTarget(Target::kReefTags);

    m_topCam = new VisionReader(0.0, 0.0, "230_Top");
    m_topCam->SetTarget(Target::kBargeAndCoralStationTags); // CHANGE THIS BACK TO CORAL STATION
    // m_topCam->SetTarget(Target::kCoralStationTags);

    nt::NetworkTableInstance ntInstance = nt::NetworkTableInstance::GetDefault();
    m_visionTable = ntInstance.GetTable("Vision");
    
    LocalReset();
}

/**
 * @brief Analyze the vision data for each camera
 *
 */
void Vision::Analyze()
{
    m_bottomCam->Analyze();
    m_topCam->Analyze();

    m_reefVisionUpdate = m_bottomCam->GetVisionUpdate();
    m_bargeAndCoralStationVisionUpdate = m_topCam->GetVisionUpdate();
}
/**
 * @brief Update the dashboard
 *
 */
void Vision::UpdateDash()
{
    m_bottomCam->UpdateDash();
    m_topCam->UpdateDash();

    m_visionTable->PutNumber("XTAR", xTAR);
    m_visionTable->PutNumber("YTAR", yTAR);
    m_visionTable->PutNumber("estXDOT", m_est_xdot);
    m_visionTable->PutNumber("estYDOT", m_est_ydot);
    m_visionTable->PutNumber("compfilt_xTAR", m_compfilt_xTAR);
    m_visionTable->PutNumber("filt_xTAR", m_filt_xTAR);
    m_visionTable->PutNumber("filt_xdot", m_filt_xdot);
    m_visionTable->PutNumber("compfilt_yTAR", m_compfilt_yTAR);
    m_visionTable->PutNumber("filt_yaw", m_compfilt_yawTAG);
    m_visionTable->PutNumber("last_xdot", m_last_xdotTAG);
    m_visionTable->PutNumber("persistence", m_persistence);
    m_visionTable->PutBoolean("hasReefVision", m_hasTarget);
    m_visionTable->PutNumber("dist2Target", m_dist2Target);
}

/**
 * @brief Local reset of the cameras
 *
 */
void Vision::LocalReset()
{
    m_bottomCam->LocalReset();
    m_topCam->LocalReset();

    m_filt_camAng = 0.0;
    m_filt_gyroRate = 0.0;
    m_compfilt_yawTAG = 0.0;
    m_compfilt_xTAR = 0.0;
    m_compfilt_yTAR = 0.0;
    m_filt_xdot = 0.0;
    m_filt_ydot = 0.0;
    m_filt_xTAR = 0.0;
    m_filt_yTAR = 0.0;
    m_est_xdot = 0.0;
    m_est_ydot = 0.0;
    m_last_xdotTAG = 0.0;
    m_last_ydotTAG = 0.0;
    m_last_compfilt_xTAR = 0.0;
    m_last_compfilt_yTAR = 0.0;
    m_compfilt_xTARdot = 0.0;
    m_compfilt_yTARdot = 0.0;
    m_last_xTAR = 0.0;
    m_last_yTAR = 0.0;

    m_hasTarget = false;
    m_last_hasTarget = false;

    m_persistence = 0;
}

void Vision::NoDriveControl()
{
    m_hasTarget = false;
    m_last_hasTarget = false;
}

double Vision::LPF(double x, double y, double K, double TAU)
{
    return y + (1.0 / TAU) * (x * K - y) * Constants::LOOPTIME;
}

std::pair<double, double> Vision::CAM2TAG(double x_CAM, double y_CAM, double yaw_TAG)
{
    double xTAG = (x_CAM * MathUtil::cosd(yaw_TAG) - y_CAM * MathUtil::sind(yaw_TAG));
    double yTAG = (x_CAM * MathUtil::sind(yaw_TAG) + y_CAM * MathUtil::cosd(yaw_TAG));
    return std::make_pair(xTAG, yTAG);
}

std::pair<double, double> Vision::TAG2CAM(double x_TAG, double y_TAG, double yaw_TAG)
{
    double xCAM = (x_TAG * MathUtil::cosd(yaw_TAG) + y_TAG * MathUtil::sind(yaw_TAG));
    double yCAM = (-x_TAG * MathUtil::sind(yaw_TAG) + y_TAG * MathUtil::cosd(yaw_TAG));
    return std::make_pair(xCAM, yCAM);
}

/**
 * @brief Drive control for the reef. Does not modify xdot or ydot
 *
 * @param xdot x velocity
 * @param ydot y velocity
 * @param psidot psi velocity
 */
void Vision::ReefDriveControl(double *xdot, double *ydot, double *psidot, double XGOAL, double YGOAL, double XLIM, double YLIM)
{
    // create local values for math operations and readability
    double l_xdotTAG = 0.0;
    double l_ydotTAG = 0.0;
    double l_psidot = 0.0;

    // bool vals for complimentary filter logic
    m_last_hasTarget = m_hasTarget;
    m_hasTarget = m_reefVisionUpdate.hasTarget;
    bool l_first_pass = !m_last_hasTarget && m_hasTarget;

    if (l_first_pass)
    {
        m_filt_camAng = m_reefVisionUpdate.yawTAG;
    }

    // complimentary filter 3d yaw value with gyro reading to reduce noise
    double l_gyro_vel = m_drivetrain->GetGyroVel();
    // frc::SmartDashboard::PutNumber("Vision/Test_Cam/gyro_Rate", l_gyro_vel);
    m_filt_gyroRate = LPF(l_gyro_vel, m_filt_gyroRate, TAU_PSI + CAM_DEL, TAU_PSI);
    m_filt_camAng = LPF(m_reefVisionUpdate.yawTAG, m_filt_camAng, 1.0, TAU_PSI);
    m_compfilt_yawTAG = m_filt_camAng + m_filt_gyroRate;

    // convert x and y cam pose into tag frame
    double xTAG, yTAG;
    std::tie(xTAG, yTAG) = CAM2TAG(m_reefVisionUpdate.xCAM, m_reefVisionUpdate.yCAM, m_compfilt_yawTAG);

    m_last_xTAR = xTAR;
    m_last_yTAR = yTAR;

    // get the target x and y in tag frame
    xTAR = XGOAL - xTAG;
    yTAR = YGOAL - yTAG;

    // get the distance to the target position
    m_dist2Target = sqrt(pow(xTAR, 2) + pow(yTAR, 2));

    // coasting logic if target is lost
    if (!m_hasTarget)
    {
        xTAR = m_last_xTAR;
        yTAR = m_last_yTAR;
        m_persistence++;
    }
    else
    {
        m_persistence = 0;
    }

    // first pass pos initialization for comp filter
    if (l_first_pass)
    {
        m_filt_xTAR = xTAR;
        m_filt_yTAR = yTAR;
    }

    // get estimated robot response
    m_est_xdot = LPF(m_last_xdotTAG * VEL_TAG_COMP, m_est_xdot, 1, TAU_ROB);
    m_est_ydot = LPF(m_last_ydotTAG * VEL_TAG_COMP, m_est_ydot, 1, TAU_ROB);

    // comp filter the targetpose and Drivetrain vel
    m_filt_xdot = LPF(-m_est_xdot, m_filt_xdot, TAU_XY + CAM_DEL, TAU_XY);
    m_filt_xTAR = LPF(xTAR, m_filt_xTAR, 1.0, TAU_XY);
    m_last_compfilt_xTAR = m_compfilt_xTAR;
    m_compfilt_xTAR = m_filt_xTAR + m_filt_xdot;
    m_compfilt_xTARdot = (m_compfilt_xTAR - m_last_compfilt_xTAR) / Constants::LOOPTIME;
    l_xdotTAG = KX_REEF * TAU_P * m_compfilt_xTARdot + KX_REEF * m_compfilt_xTAR;

    m_filt_ydot = LPF(-m_est_ydot, m_filt_ydot, TAU_XY + CAM_DEL, TAU_XY);
    m_filt_yTAR = LPF(yTAR, m_filt_yTAR, 1.0, TAU_XY);
    m_last_compfilt_yTAR = m_compfilt_yTAR;
    m_compfilt_yTAR = m_filt_yTAR + m_filt_ydot;
    m_compfilt_yTARdot = (m_compfilt_yTAR - m_last_compfilt_yTAR) / Constants::LOOPTIME;
    l_ydotTAG = KY_REEF * TAU_P * m_compfilt_yTARdot + KY_REEF * m_compfilt_yTAR;

    // tag X and Y direction control
    l_xdotTAG = MathUtil::Limit(-XLIM, XLIM, l_xdotTAG);
    l_ydotTAG = MathUtil::Limit(-YLIM, YLIM, l_ydotTAG);

    m_last_xdotTAG = l_xdotTAG;
    m_last_ydotTAG = l_ydotTAG;

    // convert tag commands to cam/robot frame
    std::tie(*xdot, *ydot) = TAG2CAM(l_xdotTAG, l_ydotTAG, m_reefVisionUpdate.yawTAG);
    // *xdot = 0.0;
    // *ydot = 0.0;

    l_psidot = (KPSI) * (-m_reefVisionUpdate.yawTAG);
    *psidot = MathUtil::Limit(-REEF_R_VEL_LIMIT, REEF_R_VEL_LIMIT, l_psidot);
    // *psidot = 0.0;

    m_visionTable->PutBoolean("Running Vision Alignment", true);

    // coasting logic if target is lost
    if (m_persistence > 5)
    {
        *xdot = 0.0;
        *ydot = 0.0;
        *psidot = 0.0;
    }
    
    m_visionTable->PutNumber("xdot", l_xdotTAG);
    m_visionTable->PutNumber("ydot", l_ydotTAG);
}

/**
 * @brief Drive control for the barge. Does not modify xdot or ydot
 *
 * @param xdot x velocity
 * @param ydot y velocity
 * @param psidot psi velocity
 */
void Vision::CoralStationDriveControl(double *xdot, double *ydot, double *psidot, double XGOAL, double YGOAL, double XLIM, double YLIM)
{
    // create local values for math operations and readability
    double l_xdotTAG = 0.0;
    double l_ydotTAG = 0.0;
    double l_psidot = 0.0;

    // bool vals for complimentary filter logic
    m_last_hasTarget = m_hasTarget;
    m_hasTarget = m_bargeAndCoralStationVisionUpdate.hasTarget;
    bool l_first_pass = !m_last_hasTarget && m_hasTarget;

    if (l_first_pass)
    {
        m_filt_camAng = m_bargeAndCoralStationVisionUpdate.yawTAG;
    }

    // complimentary filter 3d yaw value with gyro reading to reduce noise
    double l_gyro_vel = m_drivetrain->GetGyroVel();
    // frc::SmartDashboard::PutNumber("Vision/Test_Cam/gyro_Rate", l_gyro_vel);
    m_filt_gyroRate = LPF(l_gyro_vel, m_filt_gyroRate, TAU_PSI, TAU_PSI);
    m_filt_camAng = LPF(m_bargeAndCoralStationVisionUpdate.yawTAG, m_filt_camAng, 1.0, TAU_PSI);
    m_compfilt_yawTAG = m_filt_camAng + m_filt_gyroRate;

    // convert x and y cam pose into tag frame
    double xTAG, yTAG;
    std::tie(xTAG, yTAG) = CAM2TAG(m_bargeAndCoralStationVisionUpdate.xCAM, m_bargeAndCoralStationVisionUpdate.yCAM, m_compfilt_yawTAG);

    m_last_xTAR = xTAR;
    m_last_yTAR = yTAR;

    // get the target x and y in tag frame
    xTAR = XGOAL - xTAG;
    yTAR = YGOAL - yTAG;

    // get the distance to the target position
    m_dist2Target = sqrt(pow(xTAR, 2) + pow(yTAR, 2));

    // coasting logic if target is lost
    if (!m_hasTarget)
    {
        xTAR = m_last_xTAR;
        yTAR = m_last_yTAR;
        m_persistence++;
    }
    else
    {
        m_persistence = 0;
    }

    // first pass pos initialization for comp filter
    if (l_first_pass)
    {
        m_filt_xTAR = xTAR;
        m_filt_yTAR = yTAR;
    }

    // get estimated robot response
    m_est_xdot = LPF(m_last_xdotTAG * VEL_TAG_COMP, m_est_xdot, 1, TAU_ROB);
    m_est_ydot = LPF(m_last_ydotTAG * VEL_TAG_COMP, m_est_ydot, 1, TAU_ROB);

    // comp filter the targetpose and Drivetrain vel
    m_filt_xdot = LPF(-m_est_xdot, m_filt_xdot, TAU_XY + CAM_DEL, TAU_XY);
    m_filt_xTAR = LPF(xTAR, m_filt_xTAR, 1.0, TAU_XY);
    m_last_compfilt_xTAR = m_compfilt_xTAR;
    m_compfilt_xTAR = m_filt_xTAR + m_filt_xdot;
    m_compfilt_xTARdot = (m_compfilt_xTAR - m_last_compfilt_xTAR) / Constants::LOOPTIME;
    l_xdotTAG = KX_REEF * TAU_P * m_compfilt_xTARdot + KX_REEF * m_compfilt_xTAR;

    m_filt_ydot = LPF(-m_est_ydot, m_filt_ydot, TAU_XY + CAM_DEL, TAU_XY);
    m_filt_yTAR = LPF(yTAR, m_filt_yTAR, 1.0, TAU_XY);
    m_last_compfilt_yTAR = m_compfilt_yTAR;
    m_compfilt_yTAR = m_filt_yTAR + m_filt_ydot;
    m_compfilt_yTARdot = (m_compfilt_yTAR - m_last_compfilt_yTAR) / Constants::LOOPTIME;
    l_ydotTAG = KY_REEF * TAU_P * m_compfilt_yTARdot + KY_REEF * m_compfilt_yTAR;

    // tag X and Y direction control
    l_xdotTAG = MathUtil::Limit(-XLIM, XLIM, l_xdotTAG);
    l_ydotTAG = MathUtil::Limit(-YLIM, YLIM, l_ydotTAG);

    m_last_xdotTAG = l_xdotTAG;
    m_last_ydotTAG = l_ydotTAG;

    // convert tag commands to cam/robot frame
    std::tie(*xdot, *ydot) = TAG2CAM(l_xdotTAG, l_ydotTAG, m_bargeAndCoralStationVisionUpdate.yawTAG);

    l_psidot = (KPSI) * (-m_bargeAndCoralStationVisionUpdate.yawTAG);
    *psidot = MathUtil::Limit(-BARGE_R_VEL_LIMIT, BARGE_R_VEL_LIMIT, l_psidot);

    m_visionTable->PutBoolean("Running Vision Alignment", true);

    // coasting logic if target is lost
    if (m_persistence > 5)
    {
        *xdot = 0.0;
        *ydot = 0.0;
        *psidot = 0.0;
    }

    m_visionTable->PutNumber("xdot", l_xdotTAG);
    m_visionTable->PutNumber("ydot", l_ydotTAG);

}

void Vision::BargeDriveControl(double *xdot, double *ydot, double *psidot, double XGOAL, double YGOAL, double XLIM, double YLIM)
{
    //17.8
    // create local values for math operations and readability
    double l_xdotTAG = 0.0;
    double l_ydotTAG = 0.0;
    double l_psidot = 0.0;

    // bool vals for complimentary filter logic
    m_last_hasTarget = m_hasTarget;
    m_hasTarget = m_bargeAndCoralStationVisionUpdate.hasTarget;
    bool l_first_pass = !m_last_hasTarget && m_hasTarget;

    if (l_first_pass)
    {
        m_filt_camAng = m_bargeAndCoralStationVisionUpdate.yawTAG;
    }

    // complimentary filter 3d yaw value with gyro reading to reduce noise
    double l_gyro_vel = m_drivetrain->GetGyroVel();
    // frc::SmartDashboard::PutNumber("Vision/Test_Cam/gyro_Rate", l_gyro_vel);
    m_filt_gyroRate = LPF(l_gyro_vel, m_filt_gyroRate, TAU_PSI, TAU_PSI);
    m_filt_camAng = LPF(m_bargeAndCoralStationVisionUpdate.yawTAG, m_filt_camAng, 1.0, TAU_PSI);
    m_compfilt_yawTAG = m_filt_camAng + m_filt_gyroRate;

    // convert x and y cam pose into tag frame
    double xTAG, yTAG;
    std::tie(xTAG, yTAG) = CAM2TAG(m_bargeAndCoralStationVisionUpdate.xCAM, m_bargeAndCoralStationVisionUpdate.yCAM, m_compfilt_yawTAG);

    m_last_xTAR = xTAR;
    m_last_yTAR = yTAR;

    // get the target x and y in tag frame
    xTAR = XGOAL - xTAG;
    yTAR = YGOAL - yTAG;

    // get the distance to the target position
    m_dist2Target = sqrt(pow(xTAR, 2) + pow(yTAR, 2));

    // coasting logic if target is lost
    if (!m_hasTarget)
    {
        xTAR = m_last_xTAR;
        yTAR = m_last_yTAR;
        m_persistence++;
    }
    else
    {
        m_persistence = 0;
    }

    // first pass pos initialization for comp filter
    if (l_first_pass)
    {
        m_filt_xTAR = xTAR;
        m_filt_yTAR = yTAR;
    }

    // get estimated robot response
    m_est_xdot = LPF(m_last_xdotTAG * VEL_TAG_COMP, m_est_xdot, 1, TAU_ROB);
    m_est_ydot = LPF(m_last_ydotTAG * VEL_TAG_COMP, m_est_ydot, 1, TAU_ROB);

    // comp filter the targetpose and Drivetrain vel
    m_filt_xdot = LPF(-m_est_xdot, m_filt_xdot, TAU_XY + CAM_DEL, TAU_XY);
    m_filt_xTAR = LPF(xTAR, m_filt_xTAR, 1.0, TAU_XY);
    m_last_compfilt_xTAR = m_compfilt_xTAR;
    m_compfilt_xTAR = m_filt_xTAR + m_filt_xdot;
    m_compfilt_xTARdot = (m_compfilt_xTAR - m_last_compfilt_xTAR) / Constants::LOOPTIME;
    l_xdotTAG = KX_REEF * TAU_P * m_compfilt_xTARdot + KX_REEF * m_compfilt_xTAR;

    m_filt_ydot = LPF(-m_est_ydot, m_filt_ydot, TAU_XY + CAM_DEL, TAU_XY);
    m_filt_yTAR = LPF(yTAR, m_filt_yTAR, 1.0, TAU_XY);
    m_last_compfilt_yTAR = m_compfilt_yTAR;
    m_compfilt_yTAR = m_filt_yTAR + m_filt_ydot;
    m_compfilt_yTARdot = (m_compfilt_yTAR - m_last_compfilt_yTAR) / Constants::LOOPTIME;
    l_ydotTAG = KY_REEF * TAU_P * m_compfilt_yTARdot + KY_REEF * m_compfilt_yTAR;

    // tag X and Y direction control
    l_xdotTAG = MathUtil::Limit(-XLIM, XLIM, l_xdotTAG);
    l_ydotTAG = MathUtil::Limit(-YLIM, YLIM, l_ydotTAG);

    m_last_xdotTAG = l_xdotTAG;
    m_last_ydotTAG = l_ydotTAG;

    // convert tag commands to cam/robot frame
    std::tie(*xdot, *ydot) = TAG2CAM(l_xdotTAG, l_ydotTAG, m_bargeAndCoralStationVisionUpdate.yawTAG);

    l_psidot = (KPSI) * (-m_bargeAndCoralStationVisionUpdate.yawTAG);
    *psidot = MathUtil::Limit(-BARGE_R_VEL_LIMIT, BARGE_R_VEL_LIMIT, l_psidot);

    m_visionTable->PutBoolean("Running Vision Alignment", true);

    // coasting logic if target is lost
    if (m_persistence > 5)
    {
        *xdot = 0.0;
        *ydot = 0.0;
        *psidot = 0.0;
    }

    m_visionTable->PutNumber("xdot", l_xdotTAG);
    m_visionTable->PutNumber("ydot", l_ydotTAG);

}

Vision *Vision::m_instance = nullptr;