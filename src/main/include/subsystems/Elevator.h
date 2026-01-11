#pragma once

#include "Constants.h"
#include "subsystems/Subsystem.h"
#include "util/MathUtil.h"

#include "ctre/phoenix6/TalonFX.hpp"
#include "ctre/phoenix6/CANcoder.hpp"

#include "frc/DigitalInput.h"
#include <frc/DutyCycle.h>
#include <frc/DutyCycleEncoder.h>
#include <frc/Encoder.h>
#include "Joystick.h"

#include <networktables/DoubleTopic.h>
#include <networktables/NetworkTable.h>
#include <networktables/NetworkTableInstance.h>

using namespace Constants;
using namespace Constants::CAN;
using namespace Constants::DigitalIO;

class Elevator : public Subsystem
{
public:
    static Elevator *GetInstance();

    void LocalReset(void) override;
    void Stop(void) override;
    void UpdateDash(void) override;
    void StartingConfig(void);
    void Analyze(void) override;
    void Periodic(void) override;

    void GoToL1(void);
    void GoToL2(void);
    void GoToL3(void);
    void GoToL4(void);
    void GoToAbsoluteStow(void);
    void GoToNormalStow(void);
    void GoToCoralStation(void);
    void GoToProcessor(void);
    void GoToBarge(void);
    void GoToL1Algae(void);
    void GoToL2Algae(void);

    bool IsAtL1(void);
    bool IsAtL2(void);
    bool IsAtL3(void);
    bool IsAtL4(void);
    bool IsAtCoralStation(void);
    bool IsAtAbsoluteStow(void);
    bool IsAtNormalStow(void);
    bool IsAtProcessor(void);
    bool IsAtBarge(void);
    bool IsAtL1Algae(void);
    bool IsAtL2Algae(void);
    bool IsPast30Inches(void);

    void Move(double cmd);

private:
    Elevator();
    static Elevator *m_instance;

    double nwrap;
    double nwrap2;

    ctre::phoenix6::hardware::TalonFX *m_elevatorLeftFalcon;
    ctre::phoenix6::hardware::TalonFX *m_elevatorRightFalcon;
    frc::DigitalInput *dutyCycleEncoderInput;
    frc::DutyCycleEncoder *m_dutyCycleEncoder;
    frc::Encoder *m_quadratureEncoder;
    Joystick *m_userInput;

    std::shared_ptr<nt::NetworkTable> m_elevatorTable;

    double m_elevatorCurPos;
    double m_elevatorGoalPos;
    double m_elevatorPosErr;
    double m_elevatorPosCmd;
    double m_statorCurrent;
    double m_supplyCurrent;
    
    double m_elevatorCurVel;
    double m_elevatorVelErr;
    double m_elevatorVelErrInt;
    double m_elevatorVelCmd;

    double m_elevatorCmd;

    double m_delta;
    double m_rateLim;

    const double ELEVATOR_KR = 78.3333;
    const double ELEVATOR_KV = 10.0; 
    const double ELEVATOR_KP = 4.0; 
    const double ELEVATOR_TAU = 0.04; 
    const double KFF = 0.0; 

    double loop;

    //Position of each level (20 inch offset from elevator position and ground level)

    const double L1 = 0.0;
    const double L2 = 11.5;
    const double L3 = 27.5;
    const double L4 = 55.5;
    const double PROCESSOR = 11.0;
    const double ABSOLUTE_STOW = 0.5;
    const double NORMAL_STOW = 6.0;
    const double CORAL_STATION = 1.84+0.25;
    const double BARGE = 60.0;
    // const double L2_ALGAE = 44.0;
    const double L2_ALGAE = 43.5;
    const double POS_TOLERANCE = 2.0;
    
    double m_elevatorPosCheckCount;

    double m_elevatorL1Count;
    double m_elevatorL2Count;
    double m_elevatorL3Count;
    double m_elevatorL4Count;
    double m_elevatorProcessorCount;
    double m_elevatorCoralStationCount;
    double m_elevatorBargeCount;
    double m_elevatorL1AlgaeCount;
    double m_elevatorL2AlgaeCount;
    

    
    double m_elevatorCurPosDC;
    double m_elevatorRawTurns;
    double m_elevatorTurns;
    double m_elevatorLastTurns;
    double m_elevatorTurns_unwrap;
    double m_rawPosDC;
    double m_rawlastPosDC;
    double m_elevatorCurPosDC_2;
    double m_elevatorDCUW;
    const double dcOffset = 0.5715;

    double m_elevatorCurPosQUAD;
    double quadOffset;
    double m_elevatorCurPosQUAD_2;

    double m_lastPosCmd;


};