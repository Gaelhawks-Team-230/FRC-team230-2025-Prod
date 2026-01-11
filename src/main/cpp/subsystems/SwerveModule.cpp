#include "subsystems/SwerveModule.h"



/**
 * @brief Constructor for a single swerve module
 *
 * @param pRobot main robot
 * @param steerFalconID CAN ID of steer falcon
 * @param driveFalconID CAN ID of drive falcon
 * @param absoluteEncoderID CAN ID of the CANCoder ID
 * @return SwerveModule
 */
SwerveModule::SwerveModule(unsigned int steerFalconID, unsigned int driveFalconID, unsigned int absoluteEncoderID, unsigned int swerveID, double steerOffset)
{
    m_moduleID = swerveID;

    m_userInput = Joystick::GetInstance();
    m_steer = new ctre::phoenix6::hardware::TalonFX(steerFalconID);
    m_drive = new ctre::phoenix6::hardware::TalonFX(driveFalconID);
    m_steerEncoder = new ctre::phoenix6::hardware::CANcoder(absoluteEncoderID);

    m_steerOffset = steerOffset;

    StartingConfig();
    LocalReset();

    frc::DataLogManager::Start();
    wpi::log::DataLog& log = frc::DataLogManager::GetLog();
    m_DoubleLog = wpi::log::DoubleArrayLogEntry(log, "/swervemodule/driveSysId");

    nt::NetworkTableInstance ntInstance = nt::NetworkTableInstance::GetDefault();
    m_moduleTable = ntInstance.GetTable("Module " + std::to_string(m_moduleID));

}
/**
 * @brief Set Falcons to starting configuration
 *
 */
void SwerveModule::StartingConfig()
{
    if (Constants::CTRE_FACTORY_RESET)
    {
        // Factory reset the falcons
        m_steer->GetConfigurator().Apply(ctre::phoenix6::configs::TalonFXConfiguration{});
        m_drive->GetConfigurator().Apply(ctre::phoenix6::configs::TalonFXConfiguration{});
        m_steerEncoder->GetConfigurator().Apply(ctre::phoenix6::configs::CANcoderConfiguration{});
    }

    // Set current limits for drive and steer motors 
    ctre::phoenix6::configs::CurrentLimitsConfigs currLimitConfigs;
    currLimitConfigs.ctre::phoenix6::configs::CurrentLimitsConfigs::StatorCurrentLimitEnable = DRIVE_CURRENT_LIMIT;
    currLimitConfigs.ctre::phoenix6::configs::CurrentLimitsConfigs::StatorCurrentLimit = DRIVE_STATOR_CURRENT_LIMIT;
    m_drive->GetConfigurator().Apply(currLimitConfigs);

    // sets drive and steer motor deadbands
    ctre::phoenix6::configs::MotorOutputConfigs motorOutputConfigsDrive;
    ctre::phoenix6::configs::MotorOutputConfigs motorOutputConfigsSteer;
    motorOutputConfigsDrive.ctre::phoenix6::configs::MotorOutputConfigs::DutyCycleNeutralDeadband = DRIVE_DEADBAND;
    motorOutputConfigsSteer.ctre::phoenix6::configs::MotorOutputConfigs::DutyCycleNeutralDeadband = STEER_DEADBAND;
    m_drive->GetConfigurator().Apply(motorOutputConfigsDrive);
    m_steer->GetConfigurator().Apply(motorOutputConfigsSteer);

    // Set drive and steer motors to brake mode
    m_steer->SetNeutralMode(ctre::phoenix6::signals::NeutralModeValue::Brake);
    m_drive->SetNeutralMode(ctre::phoenix6::signals::NeutralModeValue::Brake);
}
/**
 * @brief Reset all variabes to default
 *
 */
void SwerveModule::LocalReset()
{
    m_driveVel = 0.0;
    m_driveMotorVel = 0.0;

    m_steerMotorVel = 0.0;
    m_steerEncoderPosition = 0.0;
    m_steerEncoderRawPosition = 0.0;
    m_steerEncoderVel = 0.0;

    m_steer_pErr = 0.0;
    m_steer_vCmd = 0.0;
    m_steer_vErr = 0.0;
    m_steer_vErrIntegrator = 0.0;
    m_steer_cmd = 0.0;

    m_rev = 0.0;

    m_drive_pErr = 0.0;
    m_drive_vCmd = 0.0;
    m_drive_vErr = 0.0;
    m_drive_vErrIntegrator = 0.0;
    m_drive_cmd = 0.0;
}
/**
 * @brief Stop all motor functions and reset variables
 *
 */
void SwerveModule::Stop()
{
    m_drive->StopMotor();
    m_steer->StopMotor();
    LocalReset();
}
/**
 * @brief Set drive falcon cmd
 *
 * @param cmd should be from -1 to 1
 * @note cmd is negated as motor direction is wrong
 */
void SwerveModule::SetDriveCmd(double cmd)
{
    if (Constants::SWERVE_CALIBRATION_MODE)
    {
        cmd = 0.0;
    }
    m_drive->Set(-cmd);
}
/**
 * @brief Set steer falcon cmd
 *
 * @param cmd has should be from -1 to 1
 * @note cmd is negated as motor direction is wrong
 */
void SwerveModule::SetSteerCmd(double cmd)
{
    if (Constants::SWERVE_CALIBRATION_MODE)
    {
        cmd = 0.0;
    }
    m_steer->Set(cmd);
}
/**
 * @brief Update dashboard with swerve module data
 *
 */
void SwerveModule::UpdateDash()
{
    std::string l_moduleName;
    l_moduleName = "Module" + std::to_string(m_moduleID) + "/";

    m_moduleTable->PutNumber("DriveVelocity", m_driveVel);
    m_moduleTable->PutNumber("SteerRawPosition", m_steerEncoderRawPosition);
    m_moduleTable->PutNumber("SteerAdjPosition", m_steerEncoderPosition);
    m_moduleTable->PutNumber("driveCmd", m_drive_cmd);
    m_moduleTable->PutNumber("steerCmd", m_steer_cmd);
    m_moduleTable->PutNumber("encoderVel", m_steerEncoderVel);
}
/**
 * @brief Collect sensor states
 * @note Fix the motor values in order to get the correct units
 *
 */
void SwerveModule::Analyze()
{
    // Read the velocity from the motor and then adjust it with the proper scale factor
    m_driveMotorVel = -m_drive->GetVelocity().GetValueAsDouble();
    m_driveVel = m_driveMotorVel * GetVelocityScaleFactor() ;
    m_steerMotorVel = -m_steer->GetVelocity().GetValueAsDouble();

    // adjust abs sensor range from -0.5 to 0.5 to -180 to 180
    // the documentation states -1 to 1 but has been observed to be -0.5 to 0.5 in testing
    m_steerEncoderRawPosition = -m_steerEncoder->GetAbsolutePosition().GetValueAsDouble() * 360.0;

    m_steerEncoderPosition = MathUtil::Wrap(m_steerEncoderRawPosition - m_steerOffset);

    // the 360.0 is the conversion factor from revolutions to degrees
    // converts from rps to degrees per second
    m_steerEncoderVel = -m_steerEncoder->GetVelocity().GetValueAsDouble() * 360.0;
}

/**
 * @brief Control swerve module
 *
 * @param vel velocity in inches per second
 * @param angle angle cmd from -180 to 180
 */
void SwerveModule::DriveControl(double vel, double angle, bool testMode)
{
    // control system for the steer motor
    if (testMode)
    {
        angle = 0.0;
    }
    m_steer_pErr = angle - m_steerEncoderPosition + 180.0 * m_rev;
    if (fabs(MathUtil::Wrap(m_steer_pErr)) > 90.0)
    {
        m_rev = !m_rev;
        m_steer_pErr += 180.0;
    }
    m_steer_pErr = MathUtil::Wrap(m_steer_pErr);
    m_steer_vCmd = STEER_kP * m_steer_pErr;
    m_steer_vErr = m_steer_vCmd - m_steerEncoderVel;
    m_steer_vErrIntegrator += m_steer_vErr * Constants::LOOPTIME;
    m_steer_vErrIntegrator = MathUtil::Limit(-STEER_kR / STEER_kV, STEER_kR / STEER_kV, m_steer_vErrIntegrator);
    m_steer_cmd = (STEER_kV / STEER_kR) * (m_steer_vErr * STEER_TAU + m_steer_vErrIntegrator);

    if (m_rev)
    {
        vel *= -1.0;
    }

    if (testMode)
    {
        double scmd;
        scmd = 0.0;
        if (m_userInput->FlightCtrlBtnPushed(17))
        {
            scmd = 0.5;
        }
        SetSteerCmd(scmd);
        printf("%f, %f, %f\n", scmd, m_steerEncoderVel, m_steerEncoderPosition);
        m_DoubleLog.Append({scmd, m_steerEncoderVel, m_steerEncoderPosition});
    }
    else
    {
        SetSteerCmd(m_steer_cmd);
        m_DoubleLog.Append({m_steer_cmd, m_steerEncoderVel, m_steerEncoderPosition});
    }

    // control system for the drive motor
    m_drive_vErr = vel - m_driveVel + kAV * m_steer_vCmd;
    m_drive_vErrIntegrator += m_drive_vErr * Constants::LOOPTIME;
    m_drive_vErrIntegrator = MathUtil::Limit(-DRIVE_kR / DRIVE_kV, DRIVE_kR / DRIVE_kV, m_drive_vErrIntegrator);
    m_drive_cmd = (DRIVE_kV / DRIVE_kR) * (m_drive_vErr * DRIVE_TAU + m_drive_vErrIntegrator);
    
    if (testMode)
    {
        double dcmd;
        dcmd = 0.0;
        if (m_userInput->FlightCtrlBtnPushed(15))
        {
            dcmd = 0.25;
        }
        SetDriveCmd(dcmd);
        printf("%f, %f\n", dcmd, m_driveMotorVel);
        m_DoubleLog.Append({dcmd, m_driveMotorVel});
    }
    else
    {
        SetDriveCmd(m_drive_cmd);
        m_DoubleLog.Append({m_drive_cmd, m_driveMotorVel});
    }
}