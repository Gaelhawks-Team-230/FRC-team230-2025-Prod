#pragma once

#include "auto/modes/AutoMode.h"

class DoNothing : public AutoMode
{
public:
    /**
     * @brief Auto that does nothing. Only use if the other teams are better than us.
     * 
     */
    DoNothing();
};