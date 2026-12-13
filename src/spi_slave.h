
#ifndef SPI_SLAVE_H
#define SPI_SLAVE_H

#include <Arduino.h>
#include <stdint.h>

#define SPI_BLOCK_SIZE 1024

bool SPI_Slave_Init();

bool SPI_Slave_ReceiveBlock();

const uint8_t* SPI_Slave_GetBuffer();

uint32_t SPI_Slave_GetReceivedBlocks();

#endif
