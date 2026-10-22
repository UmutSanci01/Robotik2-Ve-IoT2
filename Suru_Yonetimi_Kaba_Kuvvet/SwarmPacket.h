#ifndef SWARM_PACKET_H
#define SWARM_PACKET_H

#include <Arduino.h>

// ESP-NOW üzerinden havada uçuşacak şifreli veri paketi
typedef struct struct_message {
    uint8_t msgType;      // 1: Hücum Emri, 2: "Döndüm, Sürüyü Bekliyorum"
    uint8_t senderID;     // YENİ: 1 (Lider), 2 (Asker 1), 3 (Asker 2)
    uint32_t masterTime;  
    float targetYaw;      
    float targetMesafe;   
    uint32_t executeTime; 
} SwarmPacket;

extern volatile bool yeniPaketVar;
extern volatile SwarmPacket sonGelenPaket;

#endif