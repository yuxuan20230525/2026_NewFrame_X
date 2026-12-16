#ifndef HANGAR_H
#define HANGAR_H

#include "motor.h"

class Hangar 
{
    public:
        void Init(void);
        void Run(void);
		typedef enum 
			{
				Began = 0,
				Void = 1,
				Full,
			}State;
		State state = Began;
			
		typedef struct
		{
			bool Enable;
			bool flag;
		}Cmd;
	
		Cmd cmd;
    private:
        Motor *motor = {}; // Example private member variable
		PidParam InnerParam,OuterParam;
			
		void Input(void);
		bool Find_Zero(void);
};

extern Hangar hangar;

// Your header file content here hangar.motor->canInfo.totalEncoder

#endif // HANGAR_H