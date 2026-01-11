#pragma once

#include <iostream>

#include <frc/DigitalInput.h>
#include <frc/DutyCycle.h>
#include <frc/DutyCycleEncoder.h>
#include <frc/Encoder.h>

#include <networktables/DoubleTopic.h>
#include <networktables/NetworkTable.h>
#include <networktables/NetworkTableInstance.h>

#include <rev/SparkBase.h>
#include <rev/SparkMax.h>
#include <rev/config/SparkMaxConfig.h>

#include "Constants.h"
#include "subsystems/Subsystem.h"
#include "util/MathUtil.h"
#include "Joystick.h"

class AlgaeMech : public Subsystem
{
public:
    void LocalReset(void) override;
    void Analyze(void) override;
    void UpdateDash(void) override;
    void Periodic(void) override;
    void Stop(void) override;

    static AlgaeMech *GetInstance();

    void IntakeAlgae();
    void EjectAlgae();
    void ProcessorEject();
    void IdleEject();

    void WristToIntakePos();
    void WristToProcessorPos();
    void WristToShootPos();
    void WristToStow();
    void WristToGroundIntakePos();

    bool WristAtIntake(double tolerance = 0.1);
    bool WristAtProcessor(double tolerance = 0.1);
    bool WristAtShoot(double tolerance = 0.1);
    bool WristAtStow(double tolerance = 0.1);

private:
    AlgaeMech();

    void IntakeControl();
    void WristControl();

    static AlgaeMech *m_instance;

    std::shared_ptr<nt::NetworkTable> m_algaeTable;

    // SparkMaxConfig *m_configE;

    rev::spark::SparkMax *m_intake_left_motor;
    rev::spark::SparkMax *m_intake_right_motor;
    rev::spark::SparkMax *m_wrist_motor;

    frc::DigitalInput *wristEncoderInput;
    frc::DutyCycle *m_wristEncoder;

    Joystick *m_userInput;

    bool m_intakeMode;

    double m_intakeMotorCurrent;
    double m_intake_vel;
    double m_intake_cmd;
    bool m_gamePieceIntaked;
    bool m_is_algae_intake_stalled;
    int m_intake_eject_count;

    double m_wristCurPos;
    double m_wristPosCmd;
    double m_wrist_pos_err;
    double m_wristCurVel;
    double m_wristVelCmd;
    double m_wrist_vel_err;
    double m_wrist_vel_errInt;
    double m_wrist_motor_cmd;
    double m_rawPos;
    double m_wristMotorCurrent;
    double m_delta;
    double m_rateLim;
    double m_wristGoalPos;

    const double INTAKE_KR = 0.0;
    const double INTAKE_KV = 10.0;
    const double INTAKE_TAU = 0.0;

    const double INTAKE_VEL = 0.0;
    const double PROCESSOR_EJECT_VEL = 0.0;
    const double BARGE_EJECT_VEL = 0.0;

    const double WRIST_KV = 5.0;
    const double WRIST_KP = 2.0;
    const double WRIST_KR = 700.0;
    const double WRIST_TAU = 0.1;
    const double KFF = 1.0;


    const double WRIST_INTAKE_POS = 60.0;
    const double WRIST_SHOOT_POS = 145.0; // needs to be TUNED
    const double WRIST_STOW_POS = -10.0;
    const double WRIST_PROCESSOR_POS = 70.0;

    const double INTAKE_STALL_CURRENT = 18.0;
    const double ENCODER_OFFSET = 0.316;
    double m_lastPosCmd;
    double m_loopCountsAtStallCurrentIntake;
};
