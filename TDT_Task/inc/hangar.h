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
				Retreat,
				Void,
				Full,
				Fault,
			}State;
		State state = Began;
			
		typedef struct
		{
			bool Enable;
			bool flag;
		}Cmd;
	
		Cmd cmd;//hangar.cmd.flag hangar.state
    private:
        Motor *motor = {}; // Example private member variable
		PidParam InnerParam,OuterParam;
			
		void Input(void);
		bool Find_error(void);
		bool Find_Zero(void);
		void Should_exit(void);
		float Slow_Control(float ctrlPosition);
			
		float Out_Position = 0;
		
		uint16_t timeout_count = 0,Zero_count = 0,Find_count = 0,error_count = 0;
};

extern Hangar hangar;

// Your header file content here hangar.motor->canInfo.totalEncoder

#endif // HANGAR_H