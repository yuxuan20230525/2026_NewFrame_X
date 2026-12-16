#include "stm32f4xx.h"                  // Device header
#include "board.h"
#include "hangar.h"

Hangar hangar;

namespace 
{
	float homeCount = 0;
	constexpr float section = 10000;
}
void Hangar::Init(void)
{
    motor = new Motor(M2006, CAN1, 0x201); // Example initialization motors[i]->pidInner.paramPtr = &Motor_tInnerParam[i];

	motor->pidInner.paramPtr = &InnerParam;
	motor->pidInner.fbValuePtr[0] = &motor->canInfo.speed;
	motor->pidOuter.paramPtr = &OuterParam;
	motor->pidOuter.fbValuePtr[0] = &motor->canInfo.totalAngle_f;
	
	InnerParam.kp = 4.50f;
	InnerParam.ki = 0.0f;
	InnerParam.kd = 0.0f;
	InnerParam.integralErrorMax = 0;
	
	OuterParam.kp = 5.0f;
	OuterParam.ki = 0.0f;
	OuterParam.kd = 0.0f;
	OuterParam.integralErrorMax = 0;
	
	InnerParam.resultMax = 0;
    OuterParam.resultMax = 0;
	
	motor->ctrlPosition(motor->canInfo.totalAngle_f);
}

void Hangar::Input(void)
{
	switch(state)
	{
		case Began :
		{
			if(cmd.Enable)
			{
				state = Void;
			}
			break;
		}
		case Void :
		{
			if(cmd.flag == false)
			{
				state = Full;
			}
			break;
		}
		case Full :
		{
			if(cmd.flag == true)
			{
				state = Void;
			}
			break;
		}
	}
}
bool Hangar::Find_Zero(void)
{
	motor->ctrlSpeed(500);
	return (motor->canInfo.trueCurrent>750)&&(motor->canInfo.speed<300)? true :false;
}
void Hangar::Run(void)
{
    switch(state)
	{
		case Began :
		{
			cmd.Enable = Find_Zero();	
			if(cmd.Enable)
			{
				homeCount = motor->canInfo.totalAngle_f;
			}
			break;
		}
		case Void :
		{
			motor->ctrlPosition(homeCount);
			break;
		}
		case Full :
		{
			motor->ctrlPosition(homeCount-section);
			break;
		}
	}
	Input();
}
