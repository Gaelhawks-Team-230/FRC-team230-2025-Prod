#include "subsystems/Led.h"

Led *Led::GetInstance()
{
    if (m_instance == nullptr)
    {
        m_instance = new Led();
    }
    return m_instance;
}

Led::Led()
{
    ledOut0 = new frc::DigitalOutput(Constants::DigitalIO::LED_LIGHT_OUTPUT_1);
    ledOut1 = new frc::DigitalOutput(Constants::DigitalIO::LED_LIGHT_OUTPUT_2);
    ledOut2 = new frc::DigitalOutput(Constants::DigitalIO::LED_LIGHT_OUTPUT_3);
}

void Led::Analyze()
{
}

void Led::Stop()
{
    LocalReset();
}

void Led::LocalReset()
{
    DisplayBlank();   
}

void Led::UpdateDash()
{
    frc::SmartDashboard::PutBoolean("LED/Light0", ledOut0->Get());
    frc::SmartDashboard::PutBoolean("LED/Light1", ledOut1->Get());
    frc::SmartDashboard::PutBoolean("LED/Light2", ledOut2->Get());  
}

void Led::Periodic()
{
    ledOut0->Set(light0Status);
    ledOut1->Set(light1Status);
    ledOut2->Set(light2Status);
}

void Led::DisplayBlank() //000
{
    light0Status = true;
    light1Status = true;
    light2Status = true;
}

void Led::DisplayConnected() //001
{
    light0Status = false;
    light1Status = false;
    light2Status = true;
}

void Led::DisplayDisconnected() //010
{
    light0Status = false;
    light1Status = true;
    light2Status = false;
}

void Led::DisplayReefMode() //011
{
    light0Status = false;
    light1Status = true;
    light2Status = true;
}

void Led::DisplayBargeMode() //100
{
    light0Status = true;
    light1Status = false;
    light2Status = false;
}

void Led::DisplayProcessorMode() //101
{
    light0Status = true;
    light1Status = false;
    light2Status = true;
}

void Led::DisplayHasVisionTarget() //110
{
    light0Status = true;
    light1Status = true;
    light2Status = false;
}

void Led::DisplayVisionAlignment() //111
{
    light0Status = false;
    light1Status = false;
    light2Status = false;
}

Led *Led::m_instance = nullptr;