#pragma once

#include "auto/actions/WaitForTimeAction.h"
#include "RobotStateMachine.h"
#include "subsystems/Elevator.h"
#include "subsystems/CoralMech.h"
#include "subsystems/Vision/Vision.h"


class ElevatorL4Action : public WaitForTimeAction
{
private:
    RobotStateMachine *m_robotStateMachine;
    Elevator *m_elevator;
    CoralMech *m_coralMech;
    Vision *m_vision;

    std::shared_ptr<nt::NetworkTable> m_VisionTable;

public:
    ElevatorL4Action(double time);
    void Periodic();
};