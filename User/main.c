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
#define START_PWM 35    //启摆力度，太小摆不上、太大摆过头，实测定
#define START_TIME 100  //每次瞬时驱动力时长(ms)，参照值80~120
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
			if(RunState==0)
			{
				RunState=21;    //从向左摆动开始，让摆杆先离开角度传感器盲区
			}
			else
			{
				RunState=0;
			}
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
	static uint16_t Count0, Count1, Count2, CountTime;
	static uint16_t Angle0, Angle1, Angle2;    //以40ms为间隔连续采样3次角度，用于判断摆杆最高点
	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
	{
		Key_Tick();
		Angle=Sensor_GetValue();
		Speed=Encoder_Get();
		Location+=Speed;

		if(RunState==0)                          //停止
		{
			Motor_SetPWM(0);
		}
		else if(RunState==1)                     //判断：每40ms采样一次，识别最高点和进入中心区间
		{
			Count0++;
			if(Count0>=40)
			{
				Count0=0;
				Angle2=Angle1;
				Angle1=Angle0;
				Angle0=Angle;

				//右侧最高点（三次都在右侧区间，且中间一次最小）
				if(Angle0>Incycle.target+RANGE
				 && Angle1>Incycle.target+RANGE
				 && Angle2>Incycle.target+RANGE
				 && Angle1<Angle0 && Angle1<Angle2)
				{
					RunState=21;                 //转入向左摆动
				}
				//左侧最高点（三次都在左侧区间，且中间一次最大）
				if(Angle0<Incycle.target-RANGE
				 && Angle1<Incycle.target-RANGE
				 && Angle2<Incycle.target-RANGE
				 && Angle1>Angle0 && Angle1>Angle2)
				{
					RunState=31;                 //转入向右摆动
				}
				//连续两次进入中心区间，启摆完成
				if(Angle0>Incycle.target-RANGE && Angle0<Incycle.target+RANGE
				 && Angle1>Incycle.target-RANGE && Angle1<Incycle.target+RANGE)
				{
					Location=0;                  //位置归零，位置环以当前为原点
					Incycle.ErrorInt=0;          //清积分，避免错误初值冲击
					Outcycle.ErrorInt=0;
					Incycle.target=TARGET;       //目标角度复位，防止上次残留偏移影响判断
					RunState=4;
				}
			}
		}
		else if(RunState==21)                    //向左摆动（正值）
		{
			Motor_SetPWM(START_PWM);
			CountTime=START_TIME;
			RunState=22;
		}
		else if(RunState==22)                    //延时
		{
			CountTime--;
			if(CountTime==0) RunState=23;
		}
		else if(RunState==23)                    //向右摆动（负值）
		{
			Motor_SetPWM(-START_PWM);
			CountTime=START_TIME;
			RunState=24;
		}
		else if(RunState==24)                    //延时
		{
			CountTime--;
			if(CountTime==0)
			{
				Motor_SetPWM(0);
				RunState=1;                      //回到判断，继续下一轮
			}
		}
		else if(RunState==31)                    //向右摆动（负值）
		{
			Motor_SetPWM(-START_PWM);
			CountTime=START_TIME;
			RunState=32;
		}
		else if(RunState==32)                    //延时
		{
			CountTime--;
			if(CountTime==0) RunState=33;
		}
		else if(RunState==33)                    //向左摆动（正值）
		{
			Motor_SetPWM(START_PWM);
			CountTime=START_TIME;
			RunState=34;
		}
		else if(RunState==34)                    //延时
		{
			CountTime--;
			if(CountTime==0)
			{
				Motor_SetPWM(0);
				RunState=1;                      //回到判断，继续下一轮
			}
		}
		else if(RunState==4)                     //倒立摆：你原来的控制逻辑，原样保留
		{
			//摆杆倒下自动停止
			if(!((Angle>=Incycle.target-RANGE)&&(Angle<=Incycle.target+RANGE)))
			{
				RunState=0;
			}
			Count1++;
			if(Count1>=5)
			{
				Count1=0;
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

		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
	}
}



