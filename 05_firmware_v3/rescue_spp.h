#pragma once
#include <stdint.h>

namespace RescueSpp {
bool begin(uint8_t pairingPin);
bool sessionChanged();
int readByte();
void send(const uint8_t *data, uint8_t length);
}
