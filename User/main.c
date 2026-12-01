#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "Key.h"
#include "Motor.h"
#include "Timer.h"
#include "RP.h"
#include "LED.h"
#include "Encoder.h"
#include "Sensor.h"
#include "Serial.h"
#include "pid.h"

#define RANGE 500
#define TARGET 2105
uint16_t Angle;
int16_t Location;
int16_t Speed;
uint8_t RunState;
uint8_t KeyNum;

PID_Structure Incycle={
	.max=100,
	.min=-100,
	.target=TARGET,

	.Kp= 0.300,       //0.327,
	.Ki= 0.009,        //  0.009,
	.Kd= 0.811       // 0.405
};

PID_Structure Outcycle={
	.max=100,
	.min=-100,
	.target=0,

	.Kp=0.800,
	.Ki=0,
	.Kd=8.200
};

int main(void)
{
	LED_Init();
	Key_Init();
	OLED_Init();
	Timer_Init();
	Motor_Init();
	RP_Init();
	Sensor_Init();
	Encoder_Init();
	Serial_Init();
	while(1)
	{
		KeyNum=Key_GetNum();
		if(KeyNum==1)
		{
			RunState = !RunState;
		}
		if(KeyNum==2)
		{
			Outcycle.target+=408;
			if(Outcycle.target>4080)
			{
				Outcycle.target=4080;
			}
		}
			if(KeyNum==3)
		{
			Outcycle.target-=408;
			if(Outcycle.target<-4080)
			{
				Outcycle.target=-4080;
			}
		}
		if(RunState)
		{
			LED1_ON();
		}
		else LED1_OFF();


		Outcycle.Kp=RP_GetValue(1)/4095.0*1;
		Outcycle.Ki=RP_GetValue(2)/4095.0*1;
		Outcycle.Kd=RP_GetValue(3)/4095.0*10;
		Incycle.Kp=RP_GetValue(4)/4095.0*1;
		OLED_Printf(0,0,OLED_6X8,"Location");
		OLED_Printf(0,12,OLED_6X8,"Kp:%05.3f",Outcycle.Kp);
		OLED_Printf(0,20,OLED_6X8,"Ki:%05.3f",Outcycle.Ki);
		OLED_Printf(0,28,OLED_6X8,"Kd:%05.3f",Outcycle.Kd);
		OLED_Printf(0,40,OLED_6X8,"Tar:%04.0f",Outcycle.target);
		OLED_Printf(0,48,OLED_6X8,"Act:%+04d",Location);
		OLED_Printf(0,56,OLED_6X8,"Out:%+04.0f",Outcycle.out);

		OLED_Printf(64,0,OLED_6X8,"Angle");
		OLED_Printf(64,12,OLED_6X8,"Kp:%05.3f",Incycle.Kp);
		OLED_Printf(64,20,OLED_6X8,"Ki:%05.3f",Incycle.Ki);
		OLED_Printf(64,28,OLED_6X8,"Kd:%05.3f",Incycle.Kd);
		OLED_Printf(64,40,OLED_6X8,"Tar:%04.0f",Incycle.target);
		OLED_Printf(64,48,OLED_6X8,"Act:%+04d",Angle);
		OLED_Printf(64,56,OLED_6X8,"Out:%+04.0f",Incycle.out);
		OLED_Update();
	 	// Serial_Printf("%f,%f,%f,%f,%f,%f\r\n",Outcycle.target,Outcycle.actual,Outcycle.out,Incycle.target,Incycle.actual,Incycle.out);



	}
}


void TIM1_UP_IRQHandler(void)
{
	static uint16_t Count1;
	static uint16_t Count2;
	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
	{   
		Key_Tick();
		Angle=Sensor_GetValue();
		Speed=Encoder_Get();
		Location+=Speed;
		if(!((Angle>=Incycle.target-RANGE)&&(Angle<=Incycle.target+RANGE)))
		{
			RunState=0;
		}
		if(RunState==1)
		{
			Count1 ++;
			if (Count1 >= 5)
			{
				Count1 = 0;
				Incycle.actual=Angle;
				PID_Update(&Incycle);
				Motor_SetPWM(Incycle.out);
			}	
			Count2++;
			if(Count2>=40)
			{
				Count2=0;
				Outcycle.actual=Location;
				PID_Update(&Outcycle);
				Incycle.target=TARGET-Outcycle.out;
			}
		}
		else
		{
			Motor_SetPWM(0);
		}
		
		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
	}
}



