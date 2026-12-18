#include "stm32f4xx.h"                  // Device header
#include "board.h"
#include "hangar.h"

Hangar hangar;

namespace 
{
	float homeCount = 0;
	constexpr float section = 12000;
	constexpr float redundancy = 100;
	constexpr float step = 10;
}
void Hangar::Init(void)
{
    motor = new Motor(M2006, CAN1, 0x201); // Example initialization motors[i]->pidInner.paramPtr = &Motor_tInnerParam[i];

	motor->pidInner.paramPtr = &InnerParam;
	motor->pidInner.fbValuePtr[0] = &motor->canInfo.speed;
	motor->pidOuter.paramPtr = &OuterParam;
	motor->pidOuter.fbValuePtr[0] = &motor->canInfo.totalAngle_f;
	
	InnerParam.kp = 5.0f;
	InnerParam.ki = 1.0f;
	InnerParam.kd = 0.0f;
	InnerParam.integralErrorMax = 100/InnerParam.ki;
	
	OuterParam.kp = 5.0f;
	OuterParam.ki = 0.0f;
	OuterParam.kd = 0.0f;
	OuterParam.integralErrorMax = 0;
	
	InnerParam.resultMax = 10000;
    OuterParam.resultMax = 10000;
	
	motor->ctrlPosition(motor->canInfo.totalAngle_f);
	
	cmd.flag = false;
}

void Hangar::Input(void)
{
	switch(state)
	{
		case Began :
		{
			if(Find_Zero())
			{
				motor->ctrlCurrent(0);
				homeCount = motor->canInfo.totalAngle_f;
				state = Retreat;
			}
			else
			{
				timeout_count++;
				if(timeout_count >= 2500) 
				{
					Should_exit();
					state = Fault;
				}
			}
			break;
		}
		case Retreat :
		{
			if(Zero_count>20)
			{
				Out_Position = motor->canInfo.totalAngle_f;
				state = Void;
			}
			break;
		}
		case Void :
		{
			if(Find_error())
			{
				state = Fault;
				Should_exit();
			}
			else if(cmd.flag == true)
			{
				state = Full;
			}
			break;
		}
		case Full :
		{
			if(Find_error())
			{
				state = Fault;
				Should_exit();
			}
			else if(cmd.flag == false)
			{
				state = Void;
			}
			break;
		}
		case Fault :
		{
			break;
		}
		
	}
}
bool Hangar::Find_Zero(void)
{
    motor->ctrlSpeed(600);

    if (motor->canInfo.trueCurrent > 800 &&
        fabsf(motor->canInfo.speed) < 200)
    {
        Find_count++;
    }
    else
    {
        Find_count = 0;
    }

    return Find_count >= 12	;
}
bool Hangar::Find_error(void)
{
    if (fabsf(motor->canInfo.trueCurrent)>3000 && fabsf(motor->canInfo.speed)<50)
    {
        error_count++;
    }
    else
    {
        error_count = 0;
    }

    return error_count >= 5;
}
void Hangar::Run(void)
{
	if(motor->canInfo.lostFlag !=1)
	{
		switch(state)
		{
			case Began :
			{
				break;
			}
			case Retreat :
			{
				if (fabsf(motor->canInfo.trueCurrent) < 200)
				{
					Zero_count++;
				}
				else
				{
					Zero_count = 0;
				}
				break;
			}
			case Void :
			{
				motor->ctrlPosition(Slow_Control(homeCount-redundancy));	
				break;
			}
			case Full :
			{
				motor->ctrlPosition(Slow_Control(homeCount-section));
				break;
			}
			case Fault :
			{
				Should_exit();
				break;
			}
		}
		Input();
	}
}
float Hangar::Slow_Control(float ctrlPosition)
{
    float error = ctrlPosition - Out_Position;

    Out_Position += LIMIT(error, -step, step);

    return Out_Position;
}
void Hangar::Should_exit(void)
{
	motor->ctrlCurrent(0);
	motor->setOneDeforceFlag(true);
}