#include "subsystems/Elevator.h"
#include <iostream>

using namespace std;

Elevator *Elevator::GetInstance()
{
    if (m_instance == nullptr)
    {
        m_instance = new Elevator();
    }
    return m_instance;
}

Elevator::Elevator()
{
    nt::NetworkTableInstance ntInstance = nt::NetworkTableInstance::GetDefault();
    m_elevatorTable = ntInstance.GetTable("Elevator");
    m_userInput = Joystick::GetInstance();
    StartingConfig();
    LocalReset();
}

void Elevator::StartingConfig()
{
    loop = 0;
    m_elevatorLeftFalcon = new ctre::phoenix6::hardware::TalonFX(LEFT_ELEVATOR);
    m_elevatorRightFalcon = new ctre::phoenix6::hardware::TalonFX(RIGHT_ELEVATOR);

    m_elevatorLeftFalcon->SetNeutralMode(ctre::phoenix6::signals::NeutralModeValue::Brake);
    m_elevatorRightFalcon->SetNeutralMode(ctre::phoenix6::signals::NeutralModeValue::Brake);

    m_dutyCycleEncoder = new frc::DutyCycleEncoder(5);

    m_quadratureEncoder = new frc::Encoder{6, 7};

    // init for elevator
    nwrap = 0.0;
    nwrap2 = 0.0;
    m_elevatorCurPosQUAD = 0.0;
    m_elevatorRawTurns = m_dutyCycleEncoder->Get();
    m_elevatorTurns = m_elevatorRawTurns;
    m_elevatorLastTurns = m_elevatorTurns;
    m_elevatorTurns_unwrap = m_elevatorTurns + nwrap - dcOffset;
    m_elevatorCurPosDC = m_elevatorTurns_unwrap * 10.0 * 2.0; // gets position in turns then converts into inches

    m_elevatorCurPos = m_elevatorCurPosDC;
}

void Elevator::LocalReset()
{
    quadOffset = 0.0;
    m_elevatorPosErr = 0.0;
    m_elevatorPosCmd = m_elevatorCurPos;
    m_lastPosCmd = m_elevatorPosCmd;

    m_elevatorCurVel = 0.0;
    m_elevatorVelErr = 0.0;
    m_elevatorVelErrInt = 0.0;
    m_elevatorVelCmd = 0.0;

    m_elevatorCmd = 0.0;

    m_delta = 0.0;
    m_rateLim = 70.0; // WAS 40.0

    m_elevatorL1Count = 0.0;
    m_elevatorL2Count = 0.0;
    m_elevatorL3Count = 0.0;
    m_elevatorL4Count = 0.0;
    m_elevatorProcessorCount = 0.0;
    m_elevatorCoralStationCount = 0.0;
    m_elevatorBargeCount = 0.0;
    m_elevatorL1AlgaeCount = 0.0;
    m_elevatorL2AlgaeCount = 0.0;

    m_quadratureEncoder->Reset();
}

void Elevator::Stop()
{
    m_elevatorRightFalcon->StopMotor();
    m_elevatorLeftFalcon->StopMotor();
}

void Elevator::UpdateDash()
{
    m_elevatorTable->PutNumber("Goal pos", m_elevatorGoalPos);
    m_elevatorTable->PutNumber("Current pos", m_elevatorCurPos);
    m_elevatorTable->PutNumber("Pos cmd", m_elevatorPosCmd);
    m_elevatorTable->PutNumber("Current vel", m_elevatorCurVel);
    m_elevatorTable->PutNumber("Vel cmd", m_elevatorVelCmd);
    m_elevatorTable->PutNumber("motor cmd", m_elevatorCmd);
    m_elevatorTable->PutNumber("Raw pos", m_elevatorRawTurns);
    m_elevatorTable->PutNumber("wrap", nwrap);
    m_elevatorTable->PutNumber("stator current", m_statorCurrent);
    m_elevatorTable->PutNumber("supply current", m_supplyCurrent);
}

void Elevator::Analyze()
{
    m_statorCurrent = m_elevatorRightFalcon->GetStatorCurrent().GetValueAsDouble();
    m_supplyCurrent = m_elevatorRightFalcon->GetSupplyCurrent().GetValueAsDouble();

    m_elevatorRawTurns = m_dutyCycleEncoder->Get();

    m_elevatorLastTurns = m_elevatorTurns;
    m_elevatorTurns = m_elevatorRawTurns;

    nwrap = round(nwrap + m_elevatorLastTurns - m_elevatorTurns);
    m_elevatorTurns_unwrap = m_elevatorTurns + nwrap - dcOffset;
    m_elevatorCurPosDC = m_elevatorTurns_unwrap * 10.0 * 2.0;

    m_elevatorCurPos = m_elevatorCurPosDC;

    m_elevatorCurVel = (m_elevatorRightFalcon->GetVelocity().GetValueAsDouble() / 27.0 * 10.0 * 2.0);

    // is a 27:1 gearbox on actual robot
    // 40 tooth chain 1/4in
    // 10 is because 40 tooth chain at 1/4in and 2 is because of the second stage of the elevator is geared
}

void Elevator::GoToL1()
{
    m_elevatorGoalPos = L1;
    
}

void Elevator::GoToL2()
{
    m_elevatorGoalPos = L2;
    
}

void Elevator::GoToL3()
{
    m_elevatorGoalPos = L3;
    // 
}

void Elevator::GoToL4()
{
    m_elevatorGoalPos = L4;
}

void Elevator::GoToProcessor()
{
    m_elevatorGoalPos = PROCESSOR;
    
}

void Elevator::GoToCoralStation()
{
    m_elevatorGoalPos = CORAL_STATION;
    
}

void Elevator::GoToAbsoluteStow()
{
    m_elevatorGoalPos = ABSOLUTE_STOW;
    
}

void Elevator::GoToNormalStow()
{
    m_elevatorGoalPos = NORMAL_STOW;
    
}

void Elevator::GoToBarge()
{
    m_elevatorGoalPos = BARGE;
    
}

void Elevator::GoToL1Algae()
{
    m_elevatorGoalPos = L3;
    
}

void Elevator::GoToL2Algae()
{
    m_elevatorGoalPos = L2_ALGAE;
    
}

bool Elevator::IsPast30Inches()
{
    return (m_elevatorCurPos >= 30.0);
}

bool Elevator::IsAtL1()
{
    if ((fabs(m_elevatorPosCmd - L1)) <= POS_TOLERANCE)
    {
        m_elevatorL1Count++;
    }
    else
    {
        m_elevatorL1Count = 0;
    }
    if (m_elevatorL1Count >= 10)
    {
        return true;
    }
    else
    {
        return false;
    }
}

bool Elevator::IsAtL2()
{
    if ((fabs(m_elevatorPosCmd - L2)) <= POS_TOLERANCE)
    {
        m_elevatorL2Count++;
    }
    if (m_elevatorL2Count >= 10)
    {
        return true;
    }
    else
    {
        return false;
    }
}

bool Elevator::IsAtL3()
{
    if ((fabs(m_elevatorPosCmd - L3)) <= POS_TOLERANCE)
    {
        m_elevatorL3Count++;
    }
    if (m_elevatorL3Count >= 10)
    {
        return true;
    }
    else
    {
        return false;
    }
}

bool Elevator::IsAtL4()
{
    if ((fabs(m_elevatorPosCmd - L4)) <= POS_TOLERANCE)
    {
        m_elevatorL4Count++;
    }
    if (m_elevatorL4Count >= 10)
    {
        return true;
    }
    else
    {
        return false;
    }
}

bool Elevator::IsAtProcessor()
{
    return ((fabs(m_elevatorCurPos - PROCESSOR)) <= POS_TOLERANCE);
}

bool Elevator::IsAtCoralStation()
{
    return ((fabs(m_elevatorCurPos - CORAL_STATION)) <= POS_TOLERANCE);
}

bool Elevator::IsAtAbsoluteStow()
{
    return ((fabs(m_elevatorCurPos - ABSOLUTE_STOW)) <= POS_TOLERANCE);
}

bool Elevator::IsAtNormalStow()
{
    return ((fabs(m_elevatorCurPos - NORMAL_STOW)) <= POS_TOLERANCE);
}

bool Elevator::IsAtBarge()
{
    return ((fabs(m_elevatorCurPos - BARGE)) <= POS_TOLERANCE);
}

bool Elevator::IsAtL1Algae()
{
    return ((fabs(m_elevatorCurPos - L3)) <= POS_TOLERANCE);
}

bool Elevator::IsAtL2Algae()
{
    return ((fabs(m_elevatorCurPos - L2_ALGAE)) <= POS_TOLERANCE);
}

void Elevator::Move(double cmd)
{
    m_elevatorGoalPos = cmd;
}

void Elevator::Periodic()
{
    m_delta = m_rateLim * LOOPTIME;
    m_lastPosCmd = m_elevatorPosCmd;

    m_elevatorPosCmd += MathUtil::Limit(-m_delta, m_delta, (m_elevatorGoalPos - m_elevatorPosCmd));
    m_elevatorPosErr = m_elevatorPosCmd - m_elevatorCurPos;
    m_elevatorVelCmd = ELEVATOR_KP * m_elevatorPosErr + KFF*(m_elevatorPosCmd-m_lastPosCmd)/Constants::LOOPTIME;
    m_elevatorVelErr = m_elevatorVelCmd - m_elevatorCurVel;
    m_elevatorVelErrInt += m_elevatorVelErr * LOOPTIME;
    m_elevatorVelErrInt = MathUtil::Limit(-ELEVATOR_KR / ELEVATOR_KV, ELEVATOR_KR / ELEVATOR_KV, m_elevatorVelErrInt);
    m_elevatorCmd = ELEVATOR_KV / ELEVATOR_KR * (ELEVATOR_TAU * m_elevatorVelErr + m_elevatorVelErrInt);

    m_elevatorCmd = MathUtil::Limit(-1.0, 1.0, m_elevatorCmd);

    m_elevatorLeftFalcon->Set(-m_elevatorCmd);
    m_elevatorRightFalcon->Set(m_elevatorCmd);
}
Elevator *Elevator::m_instance = nullptr;