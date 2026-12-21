#ifndef __SENTINEL_H__
#define __SENTINEL_H__

#include "motor.h"

typedef enum 
{
	WAITING,
	UPING,
	WORKING,
}State_t;

class Sentinel :public Motor
{
	public:
		using Motor::Motor;

		void Init(void);
	    void Run(void);
	private:
		void Update(void);
		void StopMotor(void);
	
		State_t state = WAITING;

        PidParam motorSpeedParam {};

		float CMD_Target_Speed = 0.0f;
		float CMD_End_Target_Speed = 0.0f;
};

extern Sentinel* sentinel;

#endif
