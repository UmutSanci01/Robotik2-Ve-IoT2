#include "motor.h"

unsigned int su_an = 0, en_son = 0, en_son_print = 0;
int senaryo_adimi = 0;

void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  motor_init(21, 22);
}

void loop() {
  su_an = millis();

  if (su_an - en_son_print > 1000) {
    switch (motor_state()) {
      case INIT:  Serial.println("INITIALIZE"); break;
      case ILERI: Serial.println("ILERI"); break;
      case DUR:   Serial.println("DURUYOR"); break;
      case DON:   Serial.println("DONUYOR"); break;
    }
    en_son_print = su_an; 
  }

  if (su_an - en_son > 1000) {
    en_son = su_an;

    switch (senaryo_adimi) {
      case 0:
        motor_don(15);
        senaryo_adimi = 1;
        break;
        
      case 1:
        motor_dur();
        senaryo_adimi = 2;
        break;
        
      case 2:
        motor_ilerle(20);
        senaryo_adimi = 3;
        break;
        
      case 3:
        motor_init(21, 22);
        senaryo_adimi = 0;
        break;
    }
  }
}
