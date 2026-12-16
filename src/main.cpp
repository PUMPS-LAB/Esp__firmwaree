#include <Arduino.h>

#include "spi_slave.h"
#include "esp_err.h"


/* ======================================================
   TEST CONFIGURATION
====================================================== */

static constexpr uint32_t TEST_BLOCK_COUNT = 10000U;

static constexpr uint32_t REPORT_INTERVAL = 100U;

static constexpr uint32_t TEST_IDLE_TIMEOUT_MS = 5000U;


/* ======================================================
   TEST STATISTICS
====================================================== */

static uint32_t expected_sequence = 0U;

static uint32_t valid_blocks = 0U;

static uint32_t test_start_ms = 0U;

static uint32_t last_block_ms = 0U;

static bool test_started = false;

static bool test_finished = false;

static bool test_failed = false;


/* ======================================================
   SEQUENCE NUMBER DECODING
====================================================== */

static uint32_t DecodeSequence(
    const uint8_t *data
)
{
    return
        static_cast<uint32_t>(data[0]) |
        (static_cast<uint32_t>(data[1]) << 8) |
        (static_cast<uint32_t>(data[2]) << 16) |
        (static_cast<uint32_t>(data[3]) << 24);
}


/* ======================================================
   STOP TEST ON FAILURE
====================================================== */

static void FailTest()
{
    SPI_Slave_Stop();

    test_failed = true;

    Serial.println();

    Serial.println("===== SPI TEST FAILED =====");

    Serial.printf(
        "Valid blocks before failure: %lu\r\n",
        (unsigned long)valid_blocks
    );
}


/* ======================================================
   VALIDATE RECEIVED BLOCK
====================================================== */

static bool ValidateBlock(
    const uint8_t *data
)
{
    uint32_t sequence = DecodeSequence(data);


    /* Validate sequence number */

    if (sequence != expected_sequence)
    {
        Serial.printf(
            "Sequence error: expected=%lu received=%lu\r\n",

            (unsigned long)expected_sequence,
            (unsigned long)sequence
        );

        return false;
    }


    /* Validate every payload byte */

    for (
        size_t i = 4;
        i < SPI_BLOCK_SIZE;
        i++
    )
    {
        uint8_t expected =
            static_cast<uint8_t>(i + sequence);

        if (data[i] != expected)
        {
            Serial.printf(
                "Payload error: seq=%lu index=%u "
                "expected=0x%02X received=0x%02X\r\n",

                (unsigned long)sequence,
                (unsigned int)i,
                (unsigned int)expected,
                (unsigned int)data[i]
            );

            return false;
        }
    }

    return true;
}


/* ======================================================
   PRINT TEST RESULTS
====================================================== */

static void PrintStatistics()
{
    uint32_t elapsed =
        millis() - test_start_ms;

    uint64_t total_bytes =
        static_cast<uint64_t>(valid_blocks)
        * SPI_BLOCK_SIZE;

    double throughput = 0.0;

    if (elapsed > 0)
    {
        throughput =
            static_cast<double>(total_bytes)
            * 1000.0
            / elapsed
            / 1024.0;
    }

    Serial.printf(
        "Blocks: %lu/%lu | Bytes: %llu "
        "| Average: %.2f KiB/s\r\n",

        (unsigned long)valid_blocks,

        (unsigned long)TEST_BLOCK_COUNT,

        (unsigned long long)total_bytes,

        throughput
    );
}


/* ======================================================
   SETUP
====================================================== */

void setup()
{
    Serial.begin(115200);

    Serial.println();

    Serial.println(
        "PUMPS-LAB - SPI slave test"
    );

    Serial.println(
        "Mode 1 | DMA | 1024-byte blocks"
    );

    if (!SPI_Slave_Init())
    {
        Serial.println(
            "SPI initialization failed"
        );

        FailTest();

        return;
    }

    Serial.println(
        "Waiting for STM32 master..."
    );
}


/* ======================================================
   MAIN LOOP
====================================================== */

void loop()
{
    if (test_finished || test_failed)
    {
        delay(100);

        return;
    }


    SPI_RxResult result = SPI_Slave_Poll();


    switch (result.status)
    {
        /* ----------------------------------------------
           Waiting for transaction
        ---------------------------------------------- */

        case SPI_RxStatus::Pending:

            /*
             * No timeout before the first block.
             *
             * Once the test starts, prolonged inactivity
             * indicates that the test did not finish.
             */

            if (
                test_started &&
                (uint32_t)(millis() - last_block_ms)
                    >= TEST_IDLE_TIMEOUT_MS
            )
            {
                Serial.println(
                    "Test stalled before completion"
                );

                FailTest();
            }

            break;


        /* ----------------------------------------------
           Complete transaction
        ---------------------------------------------- */

        case SPI_RxStatus::Complete:

            if (!test_started)
            {
                test_started = true;

                test_start_ms = millis();
            }

            last_block_ms = millis();

            if (!ValidateBlock(result.data))
            {
                FailTest();

                break;
            }

            valid_blocks++;

            expected_sequence++;


            /* Periodic reporting */

            if (
                valid_blocks % REPORT_INTERVAL == 0U
            )
            {
                PrintStatistics();
            }


            /* Test complete */

            if (valid_blocks == TEST_BLOCK_COUNT)
            {
                SPI_Slave_Stop();

                test_finished = true;

                Serial.println();

                Serial.println(
                    "===== SPI TEST PASSED ====="
                );

                Serial.printf(
                    "Validated blocks: %lu\r\n",
                    (unsigned long)valid_blocks
                );

                Serial.println(
                    "Sequence errors: 0"
                );

                Serial.println(
                    "Payload errors: 0"
                );

                Serial.println(
                    "Length errors: 0"
                );

                PrintStatistics();
            }

            break;


        /* ----------------------------------------------
           Invalid transaction length
        ---------------------------------------------- */

        case SPI_RxStatus::InvalidLength:

            Serial.printf(
                "Length error: expected=%u bits "
                "received=%u bits\r\n",

                (unsigned int)(SPI_BLOCK_SIZE * 8U),

                (unsigned int)result.received_bits
            );

            FailTest();

            break;


        /* ----------------------------------------------
           ESP-IDF driver error
        ---------------------------------------------- */

        case SPI_RxStatus::DriverError:

            Serial.printf(
                "SPI driver error: %s\r\n",

                esp_err_to_name(
                    static_cast<esp_err_t>(
                        result.driver_error
                    )
                )
            );

            FailTest();

            break;
    }


    /*
     * Yield execution to FreeRTOS.
     * Avoid continuous CPU-intensive polling.
     */

    delay(1);
}