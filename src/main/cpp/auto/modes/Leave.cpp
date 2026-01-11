#include "auto/modes/Leave.h"

Leave::Leave()
{
    m_drivetrain = Drivetrain::GetInstance();
    Tconstraints l_constraints;
    l_constraints.amax = 20.0;
    l_constraints.vmax = 75.0;
    l_constraints.vmin = 0.0;

    // SetInitialRobotHeading(0.0);
    m_drivetrain->SetGyroHeading(180.0);

    AddAction(new TrajectoryAction({{7.133, 1.478, 180.0}, {6.042, 1.478, 122.088}}, l_constraints));
}