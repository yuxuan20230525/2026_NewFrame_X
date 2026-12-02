#ifndef HANGAR_H
#define HANGAR_H

#include "motor.h"

class Hangar 
{
    public:
        void Init(void);
        void Run(void);
    
    private:
        Motor motor; // Example private member variable
}

external Hangar hangar;

// Your header file content here

#endif // HANGAR_H