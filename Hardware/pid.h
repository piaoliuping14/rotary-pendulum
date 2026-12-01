#ifndef __PID_H
#define __PID_H

typedef struct{
    float out;
    float target;
    float actual;
    
    float Error0;
    float Error1;
    float ErrorInt;

    float Kp;
    float Ki;
    float Kd;

    float max;
    float min;

}PID_Structure;

void PID_Update(PID_Structure *P);

#endif
