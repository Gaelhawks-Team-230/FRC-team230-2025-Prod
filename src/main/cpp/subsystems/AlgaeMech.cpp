#include "subsystems/AlgaeMech.h"
#include <iostream>

using namespace std;
using namespace rev::spark;

AlgaeMech *AlgaeMech::GetInstance()
{
    if (m_instance == nullptr)
    {
        m_instance = new AlgaeMech();
    }
    return m_instance;
}

AlgaeMech::AlgaeMech()
{
    m_intake_left_motor = new rev::spark::SparkMax(Constants::CAN::ALGAE_LEFT_INTAKE, rev::spark::SparkMax::MotorType::kBrushless);
    m_intake_right_motor = new rev::spark::SparkMax(Constants::CAN::ALGAE_RIGHT_INTAKE, rev::spark::SparkMax::MotorType::kBrushless);
    m_wrist_motor = new rev::spark::SparkMax(Constants::CAN::ALGAE_WRIST, rev::spark::SparkMax::MotorType::kBrushless);

    // instance of absolute encoder (wrist)
    wristEncoderInput = new frc::DigitalInput(Constants::DigitalIO::ALGAE_ENCODER);
    m_wristEncoder = new frc::DutyCycle(wristEncoderInput);

    nt::NetworkTableInstance ntInstance = nt::NetworkTableInstance::GetDefault();
    m_algaeTable = ntInstance.GetTable("AlgaeMech");

    m_userInput = Joystick::GetInstance();

    LocalReset();

    SparkMaxConfig *config = new SparkMaxConfig();

    EncoderConfig encoder = {};
    encoder.UvwMeasurementPeriod(20);
    encoder.UvwAverageDepth(4);
    config->Apply(encoder);

    m_wrist_motor->Configure(*config, SparkBase::ResetMode::kResetSafeParameters, SparkBase::PersistMode::kPersistParameters);
}

/**
 * @brief resets variables
 *
 */
void AlgaeMech::LocalReset()
{
    // intake control system vars
    m_intake_vel = 0.0;
    m_intake_cmd = 0.0;
    m_lastPosCmd = 0.0;
    // intake/eject vars
    m_loopCountsAtStallCurrentIntake = 0.0;
    m_gamePieceIntaked = false;
    m_intakeMode = false;
    m_is_algae_intake_stalled = false;
    m_intake_eject_count = 0;

    // wrist control system vars
    m_wristPosCmd = 0.0;
    m_wrist_pos_err = 0.0;
    m_wristCurVel = 0.0;
    m_wristVelCmd = 0.0;
    m_wrist_vel_err = 0.0;
    m_wrist_vel_errInt = 0.0;
    m_wrist_motor_cmd = 0.0;
    // wrist feed forward vars
    m_delta = 0.0;
    m_rateLim = 150.0;
    m_wristGoalPos = 0.0;


}

/**
 * @brief sets the intake motors to intake mode
 *
 */
void AlgaeMech::IntakeAlgae()
{
    m_intakeMode = true;
    m_intake_cmd = 0.4;
}

/**
 * @brief sets the intake motors to eject mode
 *
 */
void AlgaeMech::EjectAlgae()
{
    m_intakeMode = false;
    m_intake_cmd = -1.0;
    m_gamePieceIntaked = false;
}

void AlgaeMech::ProcessorEject()
{
    m_intakeMode = false;
    m_intake_cmd = -0.25;
    m_gamePieceIntaked = false;
}

void AlgaeMech::IdleEject()
{
    if (m_intakeMode)
    {
        m_intake_cmd = 0.2;
    }
    else
    {
        m_intake_cmd = 0.0;
    }
}

/**
 * @brief sets the wrist to the intake position
 *
 */
void AlgaeMech::WristToIntakePos()
{
    m_wristGoalPos = WRIST_INTAKE_POS; 
}

/**
 * @brief sets the wrist to shoot position
 *
 */
void AlgaeMech::WristToShootPos()
{
    m_wristGoalPos = WRIST_SHOOT_POS; 
}

/**
 * @brief sets the wrist to stow position
 *
 */
void AlgaeMech::WristToStow()
{
    // checks if the there is a game piece is in the intake and if yes it does not stow
    if (m_gamePieceIntaked)
    {
        m_wristGoalPos = WRIST_PROCESSOR_POS;
        return;
    }
    m_wristGoalPos = WRIST_STOW_POS; 
}

void AlgaeMech::WristToProcessorPos()
{
    m_wristGoalPos = WRIST_PROCESSOR_POS; 
}

// void AlgaeMech::WristToGroundIntakePos()
// {
//     m_wristGoalPos = 
// }

bool AlgaeMech::WristAtIntake(double tolerance)
{
    return (m_wristCurPos <= (WRIST_INTAKE_POS + tolerance) && m_wristCurPos >= (WRIST_INTAKE_POS - tolerance));
}

bool AlgaeMech::WristAtShoot(double tolerance)
{
    return (m_wristCurPos <= (WRIST_SHOOT_POS + tolerance) && m_wristCurPos >= (WRIST_SHOOT_POS - tolerance));
}

bool AlgaeMech::WristAtProcessor(double tolerance)
{
    return (m_wristCurPos <= (WRIST_PROCESSOR_POS + tolerance) && m_wristCurPos >= (WRIST_PROCESSOR_POS - tolerance));
}

bool AlgaeMech::WristAtStow(double tolerance)
{
    return (m_wristCurPos <= (WRIST_STOW_POS + tolerance) && m_wristCurPos >= (WRIST_STOW_POS - tolerance));
}

/**
 * @brief continuously gets and sets new motor data
 *
 */
void AlgaeMech::Analyze()
{
    m_lastPosCmd = m_wristPosCmd;

    m_intake_vel = m_intake_left_motor->GetEncoder().GetVelocity() / 60.0; // Currently in RPS
    m_wristMotorCurrent = m_wrist_motor->GetOutputCurrent();
    m_intakeMotorCurrent = m_intake_left_motor->GetOutputCurrent();
    m_is_algae_intake_stalled = IsMotorStalled(m_intakeMotorCurrent, INTAKE_STALL_CURRENT, 15.0, &m_loopCountsAtStallCurrentIntake);
    m_rawPos = m_wristEncoder->GetOutput();
    m_wristCurPos = MathUtil::Wrap((m_rawPos - ENCODER_OFFSET) * 360.0);
    m_wristCurVel = -m_wrist_motor->GetEncoder().GetVelocity() / 60.0 / 96.0 * 360.0; // convert from rpm to degrees per second
}

/**
 * @brief adds data to network tables
 *
 */
void AlgaeMech::UpdateDash()
{
    m_algaeTable->PutNumber("wristPos", m_wristCurPos);
    m_algaeTable->PutNumber("wristVel", m_wristCurVel);
    m_algaeTable->PutNumber("wristMtrCmd", m_wrist_motor_cmd);
    m_algaeTable->PutNumber("intakeVel", m_intake_vel);
    m_algaeTable->PutNumber("intakeCmd", m_intake_cmd);
    m_algaeTable->PutBoolean("Has Algae", m_gamePieceIntaked);
    m_algaeTable->PutNumber("raw pos", m_rawPos);
    m_algaeTable->PutNumber("goal pos", m_wristGoalPos);
    m_algaeTable->PutNumber("integrator", m_wrist_vel_errInt);
    m_algaeTable->PutNumber("wrist motor current", m_wristMotorCurrent);
    m_algaeTable->PutNumber("intake motor current", m_intakeMotorCurrent);
    m_algaeTable->PutNumber("Intake Stalled", m_is_algae_intake_stalled);
    m_algaeTable->PutBoolean("Intake Mode", m_intakeMode);
    m_algaeTable->PutNumber("pos cmd", m_wristPosCmd);
}

void AlgaeMech::Periodic()
{
    // m_wristGoalPos = MathUtil::Limit(0.0, 100.0, m_wristGoalPos);

    m_delta = m_rateLim * Constants::LOOPTIME;
    m_wristPosCmd += MathUtil::Limit(-m_delta, m_delta, (m_wristGoalPos - m_wristPosCmd));

    if (m_is_algae_intake_stalled)
    {
        m_gamePieceIntaked = true;
    }

    if (m_gamePieceIntaked && m_intakeMode)
    {
        m_intake_cmd = 0.2;
    }

    m_intake_right_motor->Set(-m_intake_cmd);
    m_intake_left_motor->Set(m_intake_cmd);

    m_wrist_pos_err = m_wristPosCmd - m_wristCurPos;
    m_wristVelCmd = m_wrist_pos_err * WRIST_KP + KFF * (m_wristPosCmd - m_lastPosCmd) / Constants::LOOPTIME;
    m_wrist_vel_err = m_wristVelCmd - m_wristCurVel;
    m_wrist_vel_errInt += m_wrist_vel_err * Constants::LOOPTIME;
    m_wrist_vel_errInt = MathUtil::Limit(-WRIST_KR / WRIST_KV, WRIST_KR / WRIST_KV, m_wrist_vel_errInt);
    if (m_wristPosCmd < 1.0)
    {
        m_wrist_vel_errInt = MathUtil::Limit(0.0, WRIST_KR / WRIST_KV, m_wrist_vel_errInt);
    }
    m_wrist_motor_cmd = WRIST_KV / WRIST_KR * (WRIST_TAU * m_wrist_vel_err + m_wrist_vel_errInt);
    m_wrist_motor->Set(-m_wrist_motor_cmd);

    /* sets the value for the next loop count
    and is overrided if button pressed
    */ 
    m_intake_cmd = 0.0;
}

void AlgaeMech::Stop()
{
    m_intake_left_motor->StopMotor();
    m_intake_right_motor->StopMotor();
}

AlgaeMech *AlgaeMech::m_instance = nullptr;