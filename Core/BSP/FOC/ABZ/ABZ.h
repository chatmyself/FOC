#ifndef _ABZ_H
#define _ABZ_H

#include <stdbool.h>	
#include <string.h>		
#include <stdlib.h>		
#include <stdio.h>		
#include <main.h>	

extern int First_z;
extern float encoder_offset;
void encode_start(void);
float CalSensorAngle(void);
void Set_Encoder_Zero(void);
float Read_Encode(void);

#endif