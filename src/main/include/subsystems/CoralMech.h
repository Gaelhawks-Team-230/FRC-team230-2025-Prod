#pragma once

#include "Constants.h"
#include "subsystems/Subsystem.h"
#include "util/MathUtil.h"
#include "rev/SparkMax.h"

#include "frc/DigitalInput.h"
#include <frc/DutyCycle.h>
#include <frc/DutyCycleEncoder.h>
#include <frc/Encoder.h>
#include "Joystick.h"
#include "frc/smartdashboard/SmartDashboard.h"

#include <networktables/DoubleTopic.h>
#include <networktables/NetworkTable.h>
#include <networktables/NetworkTableInstance.h>

class CoralMech : public Subsystem
{
public:
    void LocalReset(void) override;
    void Analyze(void) override;
    void UpdateDash(void) override;
    void Periodic(void) override;
    void Stop(void) override;

    bool IsWristAtPickup(double tolerance = 0.1);
    bool IsWristAtDropoff(double tolerance = 0.1);
    bool IsWristUp(double tolerance = 0.1);

    void IntakeCoral();
    void EjectCoral();
    void EjectCoralL1();
    void IdleCoral();

    void MoveSwitchLeft();
    void MoveSwitchRight();
    void StopSwitch() { m_switch_motor_cmd = 0.0; };

    void MoveWristToPickup();
    void MoveWristToDropoff();
    void MoveWristToDropoffL4();
    void MoveWristToDropoffL1();
    void MoveWristToDropoffBarge();
    void MoveWristUp();

    static CoralMech *GetInstance();

private:
    CoralMech();
    static CoralMech *m_instance;

    frc::DigitalInput *wrist_encoder_input;
    frc::DutyCycle *m_wrist_encoder;

    std::shared_ptr<nt::NetworkTable> m_coralTable;

    rev::spark::SparkMax *m_intake_motor;
    rev::spark::SparkMax *m_wrist_motor;
    rev::spark::SparkMax *m_switch_motor;

    Joystick *m_userInput;

    double m_wrist_pos;
    double m_wristPosCmd;
    double m_wrist_vel;
    double m_wrist_vel_goal; // confirm whether the control system is going to be done on commands or velocities
    double m_wrist_motor_cmd;
    double m_wrist_pos_err;
    double m_wrist_vel_err;
    double m_wrist_vel_errInt;

    double m_switch_pos;
    double m_switch_vel;
    double m_switch_vel_goal; // confirm whether the control system is going to be done on commands or velocities
    double m_switch_vel_err;
    double m_switch_vel_errInt;
    double m_switch_motor_cmd;
    bool m_is_switch_stalled;
    bool m_has_coral;
    int m_intake_eject_count;
    double m_loopCountsAtStallCurrentSwitch;
    double m_loopCountsAtStallCurrentIntake;
    double m_rateLim;
    double m_delta;
    double m_wristGoalPos;

    double m_intake_motor_cmd;
    bool m_is_intake_stalled;

    // mechanism position constants (need to be updated)
    const double WRIST_PICKUP_POS = 121.5;
    const double WRIST_DROPOFF_POS = 55.0;
    const double WRIST_DROPOFF_POS_L4 = 45.0;
    const double WRIST_DROPOFF_POS_L1 = 85.0;
    const double WRIST_DROPOFF_POS_BARGE = 180.0;
    const double WRIST_UP_POS = 130.0;
    const double SWITCH_LEFT_POS = 0.0;
    const double SWITCH_RIGHT_POS = 0.0;

    // mechanism velocity constants 
    const double SWITCH_VCMD = 25.0;
    const double INTAKE_CMD = -0.5;
    const double EJECT_CMD = 0.5;
    const double EJECTL1_CMD = 0.5;

    // mechanism motor stall current constants (need to be updated)
    const double INTAKE_STALL_CURRENT = 7.5;
    const double NEO_STALL_CURRENT = 111.0;
    const double SWITCH_STALL_CURRENT = 17.0;

    // wrist control system constants (these are guesses for now; will update after sys id)
    const double WRIST_KV = 5.0;
    const double WRIST_KP = 2.5;
    const double WRIST_KR = 700;
    const double WRIST_TAU = 0.1;
    const double KFF = 1.0;

    // switch control system constants (these are guesses for now; will update after sys id)
    const double SWITCH_KV = 3.0;
    const double SWITCH_KR = 45.0;
    const double SWITCH_TAU = 0.0;

    // wrist encoder offset
    const double ENCODER_OFFSET = 0.487;  // 0.237 is level and 0.374 is all the way down. 0.487 is 0.237 + 90 degrees
    
    double m_rawPos;
    double m_lastPosCmd;
    double m_switchCurrent;  
    bool m_ejectMode;
};
