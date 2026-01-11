#include "subsystems/Climber.h"
#include "rev/config/SparkMaxConfig.h"

using namespace std;
using namespace ctre::phoenix6::hardware;
using namespace rev::spark;

Climber *Climber::m_climber = nullptr;
Climber::Climber()
{

    m_climberFalcon = new TalonFX(Constants::CAN::LEFT_CLIMBER);

    nt::NetworkTableInstance ntInstance = nt::NetworkTableInstance::GetDefault();
    m_climberTable = ntInstance.GetTable("Climber");

    m_userInput = Joystick::GetInstance();

    StartingConfig();
}

Climber *Climber::GetInstance()
{
    if (m_climber == nullptr)
    {
        m_climber = new Climber();
    }
    return m_climber;
}

void Climber::StartingConfig()
{
    // Brake mode
    m_climberFalcon->SetNeutralMode(ctre::phoenix6::signals::NeutralModeValue::Brake);

    ctre::phoenix6::configs::CurrentLimitsConfigs currLimitConfigs;
    currLimitConfigs.ctre::phoenix6::configs::CurrentLimitsConfigs::StatorCurrentLimitEnable = CLIMBER_CURRENT_LIMIT;
    currLimitConfigs.ctre::phoenix6::configs::CurrentLimitsConfigs::StatorCurrentLimit = CLIMBER_STATOR_CURRENT_LIMIT;
    m_climberFalcon->GetConfigurator().Apply(currLimitConfigs);
    m_climberFalcon->SetPosition(units::angle::turn_t{0.0});
}
void Climber::LocalReset()
{
    m_loopCountsAtStallCurrent = 0.0;
    m_climberVelCmd = 0.0;
    m_climberVelErr = 0.0;
    m_climberCmd = 0.0;
    m_climberCurVel = 0.0;
    m_climberErrInt = 0.0;
    m_climberGoalPos = 0.0;
    m_climberCurPos = 0.0;
    m_climberPosCmd = 0.0;
    m_climberPosErr = 0.0;
    m_rateLim = 40.0;
    m_delta = 0.0;
    m_maintainMode = false;
    m_stalledOnce = false;
    m_climberOn = false;

    m_loopCountsAtStallCurrentClimb = 0.0;
}

void Climber::Analyze()
{
    // Motor current
    m_motorCurrent = m_climberFalcon->GetStatorCurrent().GetValueAsDouble();

    // Velocity in degrees per second
    m_climberCurVel = ((m_climberFalcon->GetVelocity().GetValueAsDouble()) / 225.0) * 360.0;
    m_climberCurPos = (m_climberFalcon->GetPosition().GetValueAsDouble() / 225.0) * 360.0;
}

void Climber::ClimbUp()
{
    m_climberGoalPos = CLIMB_UP_CMD;
    ctre::phoenix6::configs::CurrentLimitsConfigs currLimitConfigsUp;
    currLimitConfigsUp.ctre::phoenix6::configs::CurrentLimitsConfigs::StatorCurrentLimitEnable = CLIMBER_CURRENT_LIMIT;
    currLimitConfigsUp.ctre::phoenix6::configs::CurrentLimitsConfigs::StatorCurrentLimit = 5.0_A;
    m_climberFalcon->GetConfigurator().Apply(currLimitConfigsUp);
}

void Climber::ClimbDown()
{
    m_climberGoalPos = CLIMB_DOWN_CMD;
    ctre::phoenix6::configs::CurrentLimitsConfigs currLimitConfigsDown;
    currLimitConfigsDown.ctre::phoenix6::configs::CurrentLimitsConfigs::StatorCurrentLimitEnable = CLIMBER_CURRENT_LIMIT;
    currLimitConfigsDown.ctre::phoenix6::configs::CurrentLimitsConfigs::StatorCurrentLimit = 75.0_A;
    m_climberFalcon->GetConfigurator().Apply(currLimitConfigsDown);
}

void Climber::ClimberIdle()
{
    // m_climberVelCmd = 0.0;
}

void Climber::ClimberCal()
{
    if (!m_stalledOnce)
    {
        m_climberVelCmd = CLIMB_UP_CMD;

        // If the climber is stalled going up, stop
        if (IsMotorStalled(m_motorCurrent, STALL_CURRENT_UP, MAX_LOOPCOUNTS_UP, &m_loopCountsAtStallCurrentClimb))
        {
            ClimberIdle();
            m_stalledOnce = true;
        }
    }
}

void Climber::Periodic()
{
    if (!m_climberOn)
    {
        return;
    }
    m_climberGoalPos = MathUtil::Limit(CLIMB_DOWN_CMD, 0.0, m_climberGoalPos);
    m_delta = m_rateLim * Constants::LOOPTIME;
    m_climberPosCmd += MathUtil::Limit(-m_delta, m_delta, (m_climberGoalPos - m_climberPosCmd));
    m_climberPosErr = m_climberPosCmd - m_climberCurPos;
    m_climberVelCmd = KP * m_climberPosErr;
    m_climberVelErr = m_climberVelCmd - m_climberCurVel;
    m_climberErrInt += m_climberVelErr * Constants::LOOPTIME;
    m_climberErrInt = MathUtil::Limit((-KR / KV), (KR / KV), m_climberErrInt);
    m_climberCmd = KV / KR * (TAU * m_climberVelErr + m_climberErrInt);    
    m_climberFalcon->Set(m_climberCmd);
}

void Climber::UpdateDash()
{
    m_climberTable->PutNumber("Motor Cmd", m_climberCmd);
    m_climberTable->PutNumber("Motor Current", m_motorCurrent);
    m_climberTable->PutNumber("Motor Velocity", m_climberCurVel);
    m_climberTable->PutNumber("Goal Position", m_climberGoalPos);
    m_climberTable->PutNumber("Current Position", m_climberCurPos);
    m_climberTable->PutNumber("Position Command", m_climberPosCmd);
    m_climberTable->PutNumber("Supply current", m_climberFalcon->GetSupplyCurrent().GetValueAsDouble());
}

void Climber::Stop()
{
}
