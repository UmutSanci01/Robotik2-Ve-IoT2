#ifndef FACE_H
#define FACE_H

#include <Arduino.h>

// OLED yuz, ses, dokunma ve LDR sistemini baslatir.
// ONEMLI: robot.begin() icindeki Wire.begin(17, 5) cagirildiktan SONRA cagirin.
void faceBegin();

// loop() icinde robot.run() ile birlikte cagirin.
// Hicbir delay() icermez, robot kontrol dongusunu bloklamaz.
// motorlarCalisiyor=true verilirse: uyku/lazy modlari iptal olur,
// yuzde heyecanli/mutlu ifade gosterilir.
void faceUpdate(bool motorlarCalisiyor = false);

#endif
