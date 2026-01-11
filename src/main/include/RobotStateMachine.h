#pragma once

#include "subsystems/AlgaeMech.h"
#include "subsystems/Drivetrain.h"
#include "subsystems/CoralMech.h"
#include "subsystems/Vision/Vision.h"
// #include "subsystems/LED.h"
#include "subsystems/Climber.h"
#include "subsystems/Elevator.h"
#include "subsystems/Led.h"
#include "util/Loopcount.h"
#include "frc/Errors.h"

enum class RobotMode
{
    kReef,
    kProcessor,
    kBarge,
    kClimb,
};

enum class RobotAction
{
    kIdleAction,
    kIntakeAction,
    kEjectAction,
};

enum class ElevatorState
{
    kIdleElevator,
    kStow,
    kL1,
    kL2,
    kL3,
    kL4,
};

enum class SwitchState
{
    kLeft,
    kRight,
    kIdle,
};

enum class ClimbMode
{
    kClimbUp,
    kClimbDown,
    kIdleClimb
};

class RobotStateMachine
{
private:
    static RobotStateMachine *m_robotStateMachine;
    RobotStateMachine();
    double GetAngleErrorToCS1();
    double GetAngleErrorToCS2();
    double GetAngleErrorToProcessor();

    const double GYRO_KP = 2.0;
    const double CS1_ANGLE = 45.0;
    const double CS2_ANGLE = -45.0;
    const double PROCESSOR_ANGLE = 90.0;

    std::shared_ptr<nt::NetworkTable> m_stateMachineTable;
    std::shared_ptr<nt::NetworkTable> m_coralTable;
    std::shared_ptr<nt::NetworkTable> m_algaeTable;
    std::shared_ptr<nt::NetworkTable> m_ReefCamTable;
    std::shared_ptr<nt::NetworkTable> m_BargeCamTable;
    std::shared_ptr<nt::NetworkTable> m_VisionTable;

    RobotMode m_robotMode;
    RobotAction m_robotAction;
    ElevatorState m_elevatorState;
    SwitchState m_switchState;
    ClimbMode m_climbMode;

    AlgaeMech *m_algaeMech;
    Drivetrain *m_driveTrain;
    CoralMech *m_coralMech;
    Vision *m_vision;
    Led *m_led;
    Climber *m_climber;
    Elevator *m_elevator;
    Loopcount *m_loopCount;

    bool m_align_robot = false;

    bool m_has_coral = false;
    bool m_has_algae = false;
    bool m_last_has_coral = false;
    bool m_last_has_algae = false;

    bool m_has_reefVision = false;
    bool m_has_bargeVision = false;
    bool m_isRunningVision = false;

    bool m_elevatorIsAtL1 = false;
    bool m_elevatorIsAtL2 = false;
    bool m_elevatorIsAtL3 = false;
    bool m_elevatorIsAtL4 = false;
    bool m_elevatorIsAtCoralStation = false;
    bool m_elevatorIsAtProcessor = false;
    bool m_elevatorIsAtBarge = false;
    bool m_elevatorIsAtNormalStow = false;
    bool m_elevatorIsAtAbsoluteStow = false;

    bool m_go_to_NormStow = false;
    bool m_go_to_AbsStow = false;

    int m_reefL1Stage = 0;
    int m_reefL2Stage = 0;
    int m_reefL3Stage = 0;
    int m_reefL4Stage = 0;
    int m_reefIntakeStage = 0;

    int m_reefBackupCount = 0;

    int m_bargeEjectStage = 0;
    int m_processorEjectStage = 0;

    int m_algaeIntakeStage = 0;
    int m_algaeL1Stage = 0;
    int m_algaeL2Stage = 0;

    int m_absStowStage = 0;

    double m_dist2Target = 0.0;

    int m_coral_eject_count = 0;
    int m_algae_eject_count = 0;

    bool m_goToAbsoluteStow = false;

    bool m_isAutonomous = false;

    bool m_LEDstayOn = false;
    int m_LEDcount = 0;

    void HandleReefMode(double &xdot, double &ydot, double &psidot);
    void HandleProcessorMode(double &xdot, double &ydot, double &psidot);
    void HandleBargeMode(double &xdot, double &ydot, double &psidot);
    void HandleClimbMode();
    void HandleAbsoluteStow();
    void HandleNormalStow();
    void HandleSwitchState();
    void HandleRobotAlignment(double &xdot, double &ydot, double &psidot);
    void HandleLEDs();

    void ReefL1(double &xdot, double &ydot, double &psidot);
    void ReefL2(double &xdot, double &ydot, double &psidot);
    void ReefL3(double &xdot, double &ydot, double &psidot);
    void ReefL4(double &xdot, double &ydot, double &psidot);
    void ReefIntake(double &xdot, double &ydot, double &psidot);
    void AlgaeL1(double &xdot, double &ydot, double &psidot);
    void AlgaeL2(double &xdot, double &ydot, double &psidot);
    void GroundIntakeAlgae(double &xdot, double &ydot, double &psidot);
    void ProcessorEject(double &xdot, double &ydot, double &psidot);
    void BargeEject(double &xdot, double &ydot, double &psidot);

    void AutoReefL3(double &xdot, double &ydot, double &psidot);
    void AutoReefL4(double &xdot, double &ydot, double &psidot);
    // void AutoAlgaeL2(double &xdot, double &ydot, double &psidot);
    // void AutoAlgaeL3(double &xdot, double &ydot, double &psidot);

public:
    static RobotStateMachine *GetInstance();
    void Update(double &xdot, double &ydot, double &psidot);
    void Reset();
    void UpdateDash();

    void SetReefMode() { m_robotMode = RobotMode::kReef; };
    void SetProcessorMode() { m_robotMode = RobotMode::kProcessor; };
    void SetBargeMode() { m_robotMode = RobotMode::kBarge; };
    void SetClimbMode() { m_robotMode = RobotMode::kClimb; };

    void AlignRobot() { m_align_robot = true; };
    void NoAlign() { m_align_robot = false; };

    void SetAutoMode() { m_isAutonomous = true; };
    void SetTeleopMode() { m_isAutonomous = false; };

    void IdleAction() { m_robotAction = RobotAction::kIdleAction; };
    void IntakeAction() { m_robotAction = RobotAction::kIntakeAction; };
    void EjectAction() { m_robotAction = RobotAction::kEjectAction; };

    void ElevatorStow() { m_elevatorState = ElevatorState::kStow; };
    void ElevatorL1() { m_elevatorState = ElevatorState::kL1; };
    void ElevatorL2() { m_elevatorState = ElevatorState::kL2; };
    void ElevatorL3() { m_elevatorState = ElevatorState::kL3; };
    void ElevatorL4() { m_elevatorState = ElevatorState::kL4; };

    void StowReset() { m_go_to_NormStow = true; };
    void AbsoluteStowReset() { m_go_to_AbsStow = true; };
    void NormalStowFalse() { m_go_to_NormStow = false; };
    void AbsoluteStowFalse() { m_go_to_AbsStow = false; };

    void SwitchLeft() { m_switchState = SwitchState::kLeft; };
    void SwitchRight() { m_switchState = SwitchState::kRight; };
    void SwitchIdle() { m_switchState = SwitchState::kIdle; };

    void ClimbUp() { m_climbMode = ClimbMode::kClimbUp; };
    void ClimbDown() { m_climbMode = ClimbMode::kClimbDown; };
    void ClimbIdle() { m_climbMode = ClimbMode::kIdleClimb; };

    std::string RobotModeToString(RobotMode mode);
    std::string RobotActionToString(RobotAction action);
    std::string ElevatorStateToString(ElevatorState state);
    std::string SwitchStateToString(SwitchState state);
    std::string ClimbModeToString(ClimbMode mode);
};
