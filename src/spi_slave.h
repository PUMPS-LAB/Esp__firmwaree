#ifndef SPI_SLAVE_H
#define SPI_SLAVE_H

#include <stdint.h>
#include <stddef.h>

#define SPI_BLOCK_SIZE 1024U

enum class SPI_RxStatus
{
    Pending,
    Complete,
    InvalidLength,
    DriverError
};

struct SPI_RxResult
{
    SPI_RxStatus status;

    const uint8_t *data;

    size_t received_bits;

    int32_t driver_error;
};

/* Initialize once during setup. */
bool SPI_Slave_Init();

/* Queue or check a transaction without blocking. */
SPI_RxResult SPI_Slave_Poll();

/* Prevent further transactions until reset. */
void SPI_Slave_Stop();

#endif