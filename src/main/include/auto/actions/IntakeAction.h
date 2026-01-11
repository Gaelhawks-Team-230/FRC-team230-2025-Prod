#pragma once

#include "auto/actions/WaitForTimeAction.h"
#include "RobotStateMachine.h"
#include "subsystems/CoralMech.h"

class IntakeAction : public WaitForTimeAction
{
private:
    RobotStateMachine *m_robotStateMachine;
    CoralMech *m_coralMech;

    std::shared_ptr<nt::NetworkTable> m_coralTable;
    bool m_has_coral = false;
public:
    IntakeAction(double time);
    bool IsActionComplete();
    void Periodic();
};