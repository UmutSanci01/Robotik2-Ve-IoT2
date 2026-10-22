#include "motor.h"

int state;

void motor_init(int in1, int in2)
{
  state = INIT;
}

void motor_ilerle(int step)
{
  state = ILERI;
}

void motor_dur()
{
  state = DUR;
}

void motor_don(int aci)
{
  state = DON;
}

int motor_state()
{
  return state;
}