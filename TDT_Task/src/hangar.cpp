#include "board.h"
#include "hangar.h"

Hangar hangar;

void Hangar::Init(void)
{
    motor = new Motor(M2006, CAN1, 0x203); // Example initialization
}

void Hangar::Run(void)
{
    
}
