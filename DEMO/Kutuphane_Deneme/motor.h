#ifndef MOTOR_H
#define MOTOR_H

enum {
  INIT,
  ILERI,
  DUR,
  DON
};

void motor_init(int in1, int in2);
void motor_ilerle(int step);
void motor_dur();
void motor_don(int aci);
int motor_state();

#endif