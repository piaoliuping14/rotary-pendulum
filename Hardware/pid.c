#include "stm32f10x.h"                  // Device header
#include "pid.h"

void PID_Update(PID_Structure *P)
{
	
	P->Error1 = P->Error0;
	P->Error0 = P->target - P->actual;
	
	if (P->Ki != 0)
	{
		P->ErrorInt += P->Error0;
	}
	else
	{
		P->ErrorInt = 0;
	}
	
	P->out = P->Kp * P->Error0 + P->Ki * P->ErrorInt + P->Kd * (P->Error0 - P->Error1);
	
	if (P->out > P->max) {P->out = P->max;}
	if (P->out < P->min) {P->out = P->min;}
}



