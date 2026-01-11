#include "auto/modes/Score1L4.h"

Score1L4::Score1L4()
{
    {
        Tconstraints l_constraints;
        l_constraints.amax = 200.0;
        l_constraints.vmax = 200.0;
        l_constraints.vmin = 0.0;

        SetInitialRobotHeading(180.0);
        AddAction(new ParallelAction({new TrajectoryAction({{{7.121, 4.067, 180.0}, {6.874-0.5, 4.067, 180.0}}}, l_constraints), new ElevatorL4Action(0.1)}));
        AddAction(new SeriesAction({new AlignAction(2.0), new EjectAction(0.1)})); 
    }
}