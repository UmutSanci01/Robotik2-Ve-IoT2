#ifndef SWARM_PACKET_H
#define SWARM_PACKET_H

#include <Arduino.h>

// ESP-NOW üzerinden havada uçuşacak şifreli veri paketi
typedef struct struct_message {
    uint8_t msgType;      // 0: Saat Senkronizasyonu (Kalp atışı), 1: Hareket Komutu
    uint32_t masterTime;
    float targetYaw;
    float targetMesafe;
    uint32_t executeTime;
} SwarmPacket;

extern volatile bool yeniPaketVar;
extern volatile SwarmPacket sonGelenPaket;

#endif