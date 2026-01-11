#include "auto/actions/EjectAlgaeAction.h"

EjectAlgaeAction::EjectAlgaeAction(double time): WaitForTimeAction(time)
{
    m_algaeMech = AlgaeMech::GetInstance();
}

void EjectAlgaeAction::Periodic()
{
    m_algaeMech->EjectAlgae();
    WaitForTimeAction::Periodic();
}