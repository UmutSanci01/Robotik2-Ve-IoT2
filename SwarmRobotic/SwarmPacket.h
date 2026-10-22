#ifndef SWARM_PACKET_H
#define SWARM_PACKET_H

#include <Arduino.h>

// ESP-NOW encrypted data packet for airborne transmission
typedef struct swarm_message {
    uint8_t msgType;      // 1: Attack Order, 2: "Returned, Waiting for the Herd"
    uint8_t senderId;     // NEW: 1 (Leader), 2 (Soldier 1), 3 (Soldier 2)
    uint32_t masterTime;  
    float targetYaw;      
    float targetDistance;   
    uint32_t executeTime; 
} SwarmPacket;

extern volatile bool newPacketAvailable;
extern volatile SwarmPacket latestPacket;

#endif