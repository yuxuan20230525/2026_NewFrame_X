#include "stm32f4xx.h"                  // Device header
#include "dbus.h" 
#include "motor.h"
#include "timer.h"
#include "my_math.h"
#include "Sentinel.h"

namespace{
	constexpr float MAX_Step_S = 2;
	constexpr float FEEL_MIN_CMD = 600.0f;
	constexpr float K = 2.9;
}

Sentinel* sentinel;

void Sentinel::Init(void)
{
	sentinel = new Sentinel(M3508, CAN1, 0x201);
	motorSpeedParam = {80.0f,110.0f,0.0f,1800.0f,0.1f};
	sentinel->pidInner.paramPtr = &motorSpeedParam;
	StopMotor();
}

void Sentinel::Update(void)//改变状态
{
	switch(state)
	{
		case WAITING :
		{
			if(ABS(sentinel->canInfo.speed) > FEEL_MIN_CMD)
			{
				state = UPING;
				CMD_End_Target_Speed = K * FEEL_MIN_CMD;
				sentinel->pidInner.Clear();
				CMD_Target_Speed = FEEL_MIN_CMD;
			}
			break;
		}
		case UPING :
		{
			if (ABS(sentinel->canInfo.speed) <= FEEL_MIN_CMD)
			{
				state = WAITING;
			}
			else if(ABS(CMD_Target_Speed-CMD_End_Target_Speed) <= 0.1f)
			{
				CMD_Target_Speed = CMD_End_Target_Speed;
				state = WORKING;
			}
			break;
		}
		case WORKING :
		{
			if(ABS(sentinel->canInfo.speed) <= FEEL_MIN_CMD)
			{
				state = WAITING;
			}
			break;
		}
	}
}

void Sentinel::StopMotor(void)
{
	CMD_Target_Speed = 0;
	CMD_End_Target_Speed = 0;
	sentinel->pidInner.Clear();
	sentinel->ctrlCurrent(0);
}

void Sentinel::Run(void)
{
	Update();
	
	switch(state)
	{
		case WAITING :
		{
			StopMotor();
			break;
		}			
		case UPING :
		{
			CMD_Target_Speed += LIMIT(CMD_End_Target_Speed - CMD_Target_Speed, -MAX_Step_S, MAX_Step_S);

			sentinel->ctrlSpeed(CMD_Target_Speed);
			break;
		}	
		case WORKING :
		{
			sentinel->ctrlSpeed(CMD_Target_Speed);
			break;
		}		
	}
}
