
#include <Arduino.h>
#include "spi_slave.h"

static uint32_t last_reported_blocks = 0;

/*
 * Replace this function with your actual data processing.
 */
static void ProcessReceivedBlock(const uint8_t *data)
{
    /*
     * Example: inspect the first four bytes.
     */
    Serial.printf(
        "Received: %02X %02X %02X %02X\n",
        data[0],
        data[1],
        data[2],
        data[3]
    );
}

void setup()
{
    Serial.begin(115200);

    delay(500);

    Serial.println();
    Serial.println("ESP32 SPI Slave starting...");

    if (!SPI_Slave_Init())
    {
        Serial.println("SPI initialization failed!");

        while (true)
        {
            digitalWrite(26, LOW);
            delay(1000);
        }
    }

    Serial.println("Waiting for STM32 master...");
}

void loop()
{
    /*
     * Wait for one complete 1024-byte block.
     *
     * READY goes HIGH only after the transaction
     * has been queued.
     */
    if (SPI_Slave_ReceiveBlock())
    {
        Serial.println("suu");
        const uint8_t *data = SPI_Slave_GetBuffer();

        ProcessReceivedBlock(data);

        uint32_t count = SPI_Slave_GetReceivedBlocks();

        if (count - last_reported_blocks >= 100)
        {
            Serial.printf(
                "Received %lu blocks\n",
                (unsigned long)count
            );

            last_reported_blocks = count;
        }
    }
}
