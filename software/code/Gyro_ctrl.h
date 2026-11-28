

#ifndef CODE_GYRO_CTRL_H_
#define CODE_GYRO_CTRL_H_

#include "pid.h"
//extern int last_gyro;
void Gyro_Control(PIDtype_s *PID_ERR, PIDtype_s *PID_ERR_Gyr0, int Target_Gyro);



#endif /* CODE_GYRO_CTRL_H_ */
