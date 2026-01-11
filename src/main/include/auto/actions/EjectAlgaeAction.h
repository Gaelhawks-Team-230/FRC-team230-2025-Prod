#pragma once

#include "auto/actions/WaitForTimeAction.h"
#include "subsystems/AlgaeMech.h"

class EjectAlgaeAction : public WaitForTimeAction
{
private:
    AlgaeMech *m_algaeMech;

public:
    EjectAlgaeAction(double time);
    void Periodic();
};