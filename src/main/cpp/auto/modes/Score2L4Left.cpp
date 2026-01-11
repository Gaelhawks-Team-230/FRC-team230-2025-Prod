#include "auto/modes/Score2L4Left.h"

Score2L4Left::Score2L4Left()
{
    {
        m_drivetrain = Drivetrain::GetInstance();
        Tconstraints l_constraints;
        l_constraints.amax = 200.0;
        l_constraints.vmax = 200.0;
        l_constraints.vmin = 0.0;

        Tconstraints f_constraints;
        f_constraints.amax = 250.0;
        f_constraints.vmax = 200.0;
        f_constraints.vmin = 0.0;

        // Tconstraints i_am_speed_constraints;
        // i_am_speed_constraints.amax = 250.0;
        // i_am_speed_constraints.vmax = 200.0;
        // i_am_speed_constraints.vmin = 0.0;

        m_drivetrain->SetGyroHeading(180.0);

        AddAction(new ParallelAction({new TrajectoryAction({{7.121, -1.897, -180.0}, {5.359 , -2.664, -122.088}}, l_constraints), new ElevatorL4Action(0.1)}));
        AddAction(new SeriesAction({new AlignAction(1.0), new EjectAction(0.1)})); // was 0.8
        AddAction(new ParallelAction({new TrajectoryAction({{5.167, -2.856, -122.088}, {3.488, -1.621, -122.088}, {1.003, -1.226, -(122.088+112.251)}}, f_constraints), new StowAction(0.1)}));
        AddAction(new IntakeAction(15.0));
        AddAction(new ParallelAction({new TrajectoryAction({{1.019, -1.298, -(-125.661)}, {3.783, -2.604, -(-125.661+180.0)}}, l_constraints), new SeriesAction({new WaitForTimeAction(0.5), new ElevatorL4Action(0.1)})}));
        AddAction(new SeriesAction({new AlignAction(2.0), new EjectAction(0.1)})); // was 1.4
        AddAction(new ParallelAction({new TrajectoryAction({{3.740, -2.604, -(-125.661+180.0)}, {0.827, -0.999, -(112.251+115)}}, f_constraints), new StowAction(0.1)}));
        AddAction(new IntakeAction(15.0));
        AddAction(new ParallelAction({new TrajectoryAction({{0.827, -0.999, -(-125.661)}, {3.650, -2.604, -(-125.661+180.0)}}, l_constraints), new MoveSwitchAction(0.1, false), new SeriesAction({new WaitForTimeAction(0.5), new ElevatorL4Action(0.1)})}));
        AddAction(new SeriesAction({new AlignAction(2.0), new EjectAction(0.1)})); // was 1.3
        AddAction(new StowAction(0.1));

    }
}