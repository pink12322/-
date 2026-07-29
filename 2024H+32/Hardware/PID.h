#define __PID_H__

#include "stm32f10x.h"

//PID¿ØÖÆÆ÷²ÎÊı ½á¹¹ÌåÀàĞÍ
typedef struct {
	float kp;
	float ki;
	float kd; //Ïà¹ØËÙ¶ÈPID²ÎÊı
	
	float Error0;
	float Error1;
	float Error2;			//å†ä¸Šæ¬¡è¯¯å·®
	float ErrorInt;//Îó²î
	
	float Target;
	float Actual;
	float Actual1;			//ÉÏ´ÎÊµ¼ÊÖµ
	int out;//Êä³ö
}PID_type;

void Position_PID (PID_type* PID);
void ControlI_PID(PID_type* PID,uint16_t limit);
void FenLiI_PID(PID_type* PID,uint16_t limit);
void DynamicI_PID(PID_type* PID,uint16_t k);
void PID_Offset(PID_type* PID,float limit,uint16_t pianyi);
void PerD_PID (PID_type* PID);
void Incremental_PID(PID_type* PID);
int xianfu (int input,int limit);
void PID_clear(PID_type* PID);

