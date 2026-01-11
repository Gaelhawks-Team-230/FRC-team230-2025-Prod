#include "subsystems/CoralMech.h"
#include <iostream>

using namespace std;

CoralMech *CoralMech::GetInstance()
{
    if (m_instance == nullptr)
    {
        m_instance = new CoralMech();
    }
    return m_instance;
}

CoralMech::CoralMech()
{
    // placeholder ID's for now, need to change later
    // neo motor initialization
    m_intake_motor = new rev::spark::SparkMax(Constants::CAN::CORAL_INTAKE, rev::spark::SparkMax::MotorType::kBrushless);
    m_wrist_motor = new rev::spark::SparkMax(Constants::CAN::CORAL_WRIST, rev::spark::SparkMax::MotorType::kBrushless);
    m_switch_motor = new rev::spark::SparkMax(Constants::CAN::CORAL_SWITCH, rev::spark::SparkMax::MotorType::kBrushless);

    // encoder initialization
    wrist_encoder_input = new frc::DigitalInput(Constants::DigitalIO::CORAL_ENCODER);
    m_wrist_encoder = new frc::DutyCycle(wrist_encoder_input);

    nt::NetworkTableInstance ntInstance = nt::NetworkTableInstance::GetDefault();
    m_coralTable = ntInstance.GetTable("CoralMech");

    m_userInput = Joystick::GetInstance();

    LocalReset();
}

void CoralMech::LocalReset()
{
    m_rawPos = m_wrist_encoder->GetOutput();
    m_wrist_pos = -MathUtil::Wrap((m_rawPos - ENCODER_OFFSET) * 360.0 - 180.0) + 180.0;
    m_wristPosCmd = m_wrist_pos;
    m_lastPosCmd = m_wristPosCmd;
    m_wristGoalPos = WRIST_PICKUP_POS;
    m_wrist_vel = 0.0;
    m_wrist_vel_goal = 0.0;
    m_wrist_motor_cmd = 0.0;
    m_wrist_pos_err = 0.0;
    m_wrist_vel_err = 0.0;
    m_wrist_vel_errInt = 0.0;

    m_switch_pos = 0.0;
    m_switch_motor_cmd = 0.0;
    m_switch_vel = 0.0;
    m_switch_vel_err = 0.0;
    m_switch_vel_errInt = 0.0;
    m_switch_vel_goal = 0.0;
    m_is_switch_stalled = false;

    m_intake_motor_cmd = 0.0;
    m_intake_eject_count = 0;
    m_is_intake_stalled = false;
    m_has_coral = true;
    m_ejectMode = false;

    m_loopCountsAtStallCurrentIntake = 0.0;
    m_loopCountsAtStallCurrentSwitch = 0.0;

    m_delta = 0.0;
    m_rateLim = 150.0;
}

void CoralMech::Analyze()
{

    // if (m_userInput->GetGamepadButton(4))
    // {
    //     m_wristGoalPos = 55.0;
    // }

    // if (abs(m_userInput->GetGamepad_RAW_R()) >= 0.05)
    // {
    //     m_wristGoalPos -= m_userInput->GetGamepad_RAW_R() * 0.5;
    // }

    m_rawPos = m_wrist_encoder->GetOutput();
    m_wrist_pos = -MathUtil::Wrap((m_rawPos - ENCODER_OFFSET) * 360.0 - 180.0) + 180.0;
    m_wrist_vel = m_wrist_motor->GetEncoder().GetVelocity() / 60.0 / 96.0 * 360.0; // convert from rpm to degrees per second

    m_switch_pos = m_switch_motor->GetEncoder().GetPosition();
    m_switch_vel = m_switch_motor->GetEncoder().GetVelocity() / 60.0 / 26.0 * 30.0 * 0.197; // rpm to rps to in/s

    m_is_switch_stalled = IsMotorStalled(m_switch_motor->GetOutputCurrent(), SWITCH_STALL_CURRENT, 10.0, &m_loopCountsAtStallCurrentSwitch);
    m_is_intake_stalled = IsMotorStalled(m_intake_motor->GetOutputCurrent(), INTAKE_STALL_CURRENT, 5.0, &m_loopCountsAtStallCurrentIntake);
    m_switchCurrent = m_switch_motor->GetOutputCurrent();

    if (m_is_intake_stalled)
    {
        m_has_coral = true;
    }
}

void CoralMech::UpdateDash()
{
    m_coralTable->PutNumber("Wrist Position", m_wrist_pos);
    m_coralTable->PutNumber("Wrist Command", m_wristPosCmd);
    m_coralTable->PutNumber("Wrist raw Pos", m_rawPos);
    m_coralTable->PutNumber("Wrist Goal Position", m_wristGoalPos);
    m_coralTable->PutNumber("Wrist Velocity", m_wrist_vel);
    m_coralTable->PutNumber("Switch Position", m_switch_pos);
    m_coralTable->PutNumber("Switch Command", m_switch_motor_cmd);
    m_coralTable->PutNumber("Switch Current", m_switchCurrent);
    m_coralTable->PutNumber("Intake Current", m_intake_motor->GetOutputCurrent());
    m_coralTable->PutBoolean("Switch Stalled", m_is_switch_stalled);
    m_coralTable->PutNumber("Intake Command", m_intake_motor_cmd);
    m_coralTable->PutBoolean("Intake Stalled", m_is_intake_stalled);
    m_coralTable->PutBoolean("Has Coral", m_has_coral);
    m_coralTable->PutNumber("switch goal vel", m_switch_vel_goal);
    m_coralTable->PutNumber("switch vel", m_switch_vel);
    m_coralTable->PutNumber("Loopcounts at Stall curr intake", m_loopCountsAtStallCurrentIntake);
}

void CoralMech::Periodic()
{
    // Switch control

    m_switch_vel_err = m_switch_vel_goal - m_switch_vel;
    m_switch_vel_errInt += m_switch_vel_err * Constants::LOOPTIME;
    m_switch_vel_errInt = MathUtil::Limit(-SWITCH_KR / SWITCH_KV, SWITCH_KR / SWITCH_KV, m_switch_vel_errInt);
    m_switch_motor_cmd = (SWITCH_KV / SWITCH_KR) * (SWITCH_TAU * m_switch_vel_err + m_switch_vel_errInt);
    m_switch_motor_cmd = MathUtil::Limit(-0.5, 0.5, m_switch_motor_cmd);

    double currentLim = 1.5 * NEO_STALL_CURRENT * pow(15.0 / SWITCH_KR, 2);
    if (m_switchCurrent > currentLim || m_switch_vel_goal == 0.0)
    {
        m_switch_vel_goal = 0.0;
        m_switch_vel_errInt = 0.0;
        m_switch_motor_cmd = 0.0;
    }
    m_switch_motor->Set(m_switch_motor_cmd);

    // Wrist control
    m_wristGoalPos = MathUtil::Limit(40.0, 180.0, m_wristGoalPos);

    m_delta = m_rateLim * Constants::LOOPTIME;
    m_lastPosCmd = m_wristPosCmd;
    m_wristPosCmd += MathUtil::Limit(-m_delta, m_delta, (m_wristGoalPos - m_wristPosCmd));

    m_wrist_pos_err = m_wristPosCmd - m_wrist_pos;
    m_wrist_vel_goal = WRIST_KP * m_wrist_pos_err + KFF * (m_wristPosCmd - m_lastPosCmd) / Constants::LOOPTIME;
    m_wrist_vel_err = m_wrist_vel_goal - m_wrist_vel;
    m_wrist_vel_errInt += m_wrist_vel_err * Constants::LOOPTIME;
    m_wrist_vel_errInt = MathUtil::Limit(-WRIST_KR / WRIST_KV, WRIST_KR / WRIST_KV, m_wrist_vel_errInt);
    m_wrist_motor_cmd = (WRIST_KV / WRIST_KR) * (WRIST_TAU * m_wrist_vel_err + m_wrist_vel_errInt);
    m_wrist_motor->Set(m_wrist_motor_cmd);

    // if (m_has_coral && !m_ejectMode)
    // {
    //     m_intake_motor_cmd = -0.06;
    // }

    m_intake_motor->Set(m_intake_motor_cmd);

    /* sets the value for the next loop count
    and is overrided if button pressed
    */
    // m_intake_motor_cmd = 0.0;
}

void CoralMech::Stop()
{
    m_intake_motor->StopMotor();
    m_wrist_motor->StopMotor();
    m_switch_motor->StopMotor();
}

void CoralMech::MoveWristUp()
{
    m_wristGoalPos = WRIST_UP_POS;
}

void CoralMech::MoveWristToPickup()
{
    m_wristGoalPos = WRIST_PICKUP_POS;
}

void CoralMech::MoveWristToDropoff()
{
    m_wristGoalPos = WRIST_DROPOFF_POS;
}

void CoralMech::MoveWristToDropoffL1()
{
    m_wristGoalPos = WRIST_DROPOFF_POS_L1;
}

void CoralMech::MoveWristToDropoffL4()
{
    m_wristGoalPos = WRIST_DROPOFF_POS_L4;
}

void CoralMech::MoveWristToDropoffBarge()
{
    m_wristGoalPos = WRIST_DROPOFF_POS_BARGE;
}

bool CoralMech::IsWristAtPickup(double tolerance)
{
    return (m_wrist_pos <= (WRIST_PICKUP_POS + tolerance) && m_wrist_pos >= (WRIST_PICKUP_POS - tolerance));
}

bool CoralMech::IsWristAtDropoff(double tolerance)
{
    return (m_wrist_pos <= (WRIST_DROPOFF_POS + tolerance) && m_wrist_pos >= (WRIST_DROPOFF_POS - tolerance));
}

bool CoralMech::IsWristUp(double tolerance)
{
    return (m_wrist_pos <= (WRIST_UP_POS + tolerance) && m_wrist_pos >= (WRIST_UP_POS - tolerance));
}

void CoralMech::MoveSwitchLeft()
{
    m_switch_vel_goal = -SWITCH_VCMD;
}

void CoralMech::MoveSwitchRight()
{
    m_switch_vel_goal = SWITCH_VCMD;
}

void CoralMech::IntakeCoral()
{
    m_intake_motor_cmd = INTAKE_CMD;
    m_ejectMode = false;
}

void CoralMech::EjectCoral()
{
    m_intake_motor_cmd = EJECT_CMD;
    m_ejectMode = true;
    m_has_coral = false;
}

void CoralMech::EjectCoralL1()
{
    m_intake_motor_cmd = EJECTL1_CMD;
    m_ejectMode = true;
    m_has_coral = false;
}

void CoralMech::IdleCoral()
{
    if (!m_ejectMode)
    {
        m_intake_motor_cmd = -0.06;
    }
    else
    {
        m_intake_motor_cmd = 0.0;
    }
}

CoralMech *CoralMech::m_instance = nullptr;