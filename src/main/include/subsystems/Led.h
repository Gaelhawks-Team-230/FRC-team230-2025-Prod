#pragma once

#include "subsystems/Subsystem.h"
#include <frc/DigitalOutput.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include "Constants.h"

class Led : public Subsystem
{
public:
    void LocalReset(void) override;
    void Analyze(void) override;
    void UpdateDash(void) override;
    void Periodic(void) override;
    void Stop(void) override;

    void DisplayBlank(void);
    void DisplayConnected(void);
    void DisplayDisconnected(void);
    void DisplayReefMode(void);
    void DisplayBargeMode(void);
    void DisplayProcessorMode(void);
    void DisplayHasVisionTarget(void);
    void DisplayVisionAlignment(void);

    static Led *GetInstance();

private:
    Led();
    static Led *m_instance;
    frc::DigitalOutput *ledOut0;
    frc::DigitalOutput *ledOut1;
    frc::DigitalOutput *ledOut2;
    
    bool light0Status;
    bool light1Status;
    bool light2Status;

};