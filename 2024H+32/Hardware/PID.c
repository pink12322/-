/*******************************************************************************************************************
* �ļ�����          PID
* ��������          MDK 5.42a
* ����ƽ̨          STM32F103
*
* �޸ļ�¼
* ����              ����                ��ע
* 2025-07-6       SeekinDream         first version
********************************************************************************************************************/

#include "PID.h"
#include "math.h"

/**************************************************************************
�������ܣ�λ��ʽPID��������ȫ��������PID��������
��ڲ������������
����  ֵ�����PWM
**************************************************************************/
void Position_PID (PID_type* PID)
{ 	
		PID->Error1 = PID->Error0;																			//��ȡ�ϴ����
		PID->Error0 = PID->Target - PID->Actual;                   			//���㱾��ƫ��
	
		if (PID->ki != 0)					//���ki��Ϊ0
		{
			PID->ErrorInt += PID->Error0;	//����������
		}
		else							//����
		{
			PID->ErrorInt = 0;			//������ֱ�ӹ�0
		}

		
		//PID����
		PID->out = PID->kp * PID->Error0 
						 + PID->ki * PID->ErrorInt 
						 + PID->kd * (PID->Error0 - PID->Error1);
}

/**************************************************************************
�����޷�ʽPID����������ֹ������ȱ��ͣ�
������������������ƴ�С
����ֵ��������
**************************************************************************/
void ControlI_PID(PID_type* PID,uint16_t limit)
{
		PID->Error1 = PID->Error0;																			//��ȡ�ϴ����
		PID->Error0 = PID->Target - PID->Actual;                   			//���㱾��ƫ��
	
		if (PID->ki != 0)					//���ki��Ϊ0
		{
			PID->ErrorInt += PID->Error0;	//����������
		}
		else							//����
		{
			PID->ErrorInt = 0;			//������ֱ�ӹ�0
		}
		
		if (PID->ErrorInt > limit) PID->ErrorInt = limit;
		if (PID->ErrorInt < -limit) PID->ErrorInt = -limit;
		
		//PID����
		PID->out = PID->kp * PID->Error0 
						 + PID->ki * PID->ErrorInt 
						 + PID->kd * (PID->Error0 - PID->Error1);
}

/**************************************************************************
���ַ���ʽPID��������һ�����ڶ�λ�ÿ��ƣ���ֹ������
��������������������ֵ
����ֵ��������
**************************************************************************/
void FenLiI_PID(PID_type* PID,uint16_t limit)
{
		PID->Error1 = PID->Error0;																			//��ȡ�ϴ����
		PID->Error0 = PID->Target - PID->Actual;                   			//���㱾��ƫ��
	
		if (PID->ki != 0 && fabs(PID->Error0) < limit)					//���ki��Ϊ0�����С����ֵ
		{
			PID->ErrorInt += PID->Error0;	//����������
		}
		else							//����
		{
			PID->ErrorInt = 0;			//������ֱ�ӹ�0
		}
		
		//PID����
		PID->out = PID->kp * PID->Error0 
						 + PID->ki * PID->ErrorInt 
						 + PID->kd * (PID->Error0 - PID->Error1);
}

/**************************************************************************
��̬����ʽPID��������һ�����ڶ�λ�ÿ��ƣ���ֹ������
��������������������ֵ
����ֵ��������
**************************************************************************/
void DynamicI_PID(PID_type* PID,uint16_t k)
{
		PID->Error1 = PID->Error0;																			//��ȡ�ϴ����
		PID->Error0 = PID->Target - PID->Actual;                   			//���㱾��ƫ��
		

		PID->ErrorInt += PID->Error0 * 1/(k * fabs(PID->Error0) + 1);	//����������
		if(fabs(PID->Error0)<0.5) PID->ErrorInt = 0;
		
		//PID����
		PID->out = PID->kp * PID->Error0 
						 + PID->ki * PID->ErrorInt 
						 + PID->kd * (PID->Error0 - PID->Error1);
}

/**************************************************************************
�������ܣ�΢������ʽPID����������
��ڲ������������
����  ֵ�����PWM
**************************************************************************/
void PerD_PID (PID_type* PID)
{ 	
	
		PID->Error1 = PID->Error0;																			//��ȡ�ϴ����
		PID->Error0 = PID->Target - PID->Actual;                   			//���㱾��ƫ��
	
		if (PID->ki != 0)					//���ki��Ϊ0
		{
			PID->ErrorInt += PID->Error0;	//����������
		}
		else							//����
		{
			PID->ErrorInt = 0;			//������ֱ�ӹ�0
		}
		
		//PID����
		PID->out = PID->kp * PID->Error0 
						 + PID->ki * PID->ErrorInt 
						 + PID->kd * (PID->Actual - PID->Actual1);
		
		PID->Actual1 = PID->Actual;
}

/**************************************************************************
�������ܣ�����ʽPID������
��ڲ�����PID�ṹ��ָ��
����ֵ����
**************************************************************************/
void Incremental_PID(PID_type* PID)
{
	PID->Error2 = PID->Error1;				//������ʷ���
	PID->Error1 = PID->Error0;
	PID->Error0 = PID->Target - PID->Actual;	//���㱾�����

	//����ʽPID����
	PID->out += PID->kp * (PID->Error0 - PID->Error1)
		  + PID->ki * PID->Error0
		  + PID->kd * (PID->Error0 - 2 * PID->Error1 + PID->Error2);
}


/***************************************************************************
���ƫ��+��������
��С������һ�����
***************************************************************************/
void PID_Offset(PID_type* PID,float limit,uint16_t pianyi)
{
	if ((PID->out) > limit ) PID->out +=pianyi;
	else if ((PID->out) < limit ) PID->out -=pianyi;
}

int xianfu (int input,int limit)
{
	if(input>limit)input = limit;
	if(input<-limit)input = -limit;
	return input;
}

void PID_clear(PID_type* PID)
{
		PID->Error0 = 0;
		PID->Error1 = 0;
		PID->Error2 = 0;
		PID->ErrorInt = 0;
}
