#pragma once
// Arduino IDE: 0 = 比赛 UART2 (GPIO16/17), 1 = Rescue-ESP32 蓝牙遥控。
#ifndef RESCUE_BLUETOOTH_SPP
#define RESCUE_BLUETOOTH_SPP 0
#endif
#if RESCUE_BLUETOOTH_SPP != 0 && RESCUE_BLUETOOTH_SPP != 1
#error "Set RESCUE_BLUETOOTH_SPP to 0 or 1"
#endif
