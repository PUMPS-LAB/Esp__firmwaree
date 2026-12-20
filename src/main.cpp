#include <Arduino.h>

#include "spi_slave.h"
#include "packet.h"


/* ======================================================
   TEST CONFIGURATION
====================================================== */

static constexpr uint32_t TEST_BLOCK_COUNT = 600U;

static constexpr uint32_t TEST_IDLE_TIMEOUT_MS = 5000U;

static constexpr uint32_t UART_BAUD_RATE = 460800U;


/* ======================================================
   TEST STATISTICS
====================================================== */

static uint32_t expected_sequence = 0U;
static uint32_t valid_blocks = 0U;
static uint32_t last_block_ms = 0U;

static bool test_started = false;
static bool test_finished = false;
static bool test_failed = false;

static uint16_t decoded_samples[PACKET_SCT_SAMPLES];


/* ======================================================
   ERROR DIAGNOSTICS
====================================================== */

enum class TestError : uint8_t
{
    None = 0,
    SpiInit,
    PacketDecode,
    Session,
    Sequence,
    SampleIndex,
    Timestamp,
    UartWrite,
    Timeout,
    InvalidLength,
    SpiDriver
};

static volatile TestError test_error = TestError::None;

static volatile PacketStatus packet_decode_status = PACKET_OK;


/* ======================================================
   STOP TEST ON FAILURE
====================================================== */

static void FailTest(TestError error)
{
    SPI_Slave_Stop();

    test_error = error;

    test_failed = true;

    /*
     * Do not print error messages on Serial.
     * UART is reserved for binary packets.
     */
}


/* ======================================================
   VALIDATE RECEIVED BLOCK
====================================================== */

static bool ValidateBlock(const uint8_t *data)
{
    PacketSctMeta meta;

    PacketStatus status = Packet_DecodeSct(
        data,
        SPI_BLOCK_SIZE,
        &meta,
        decoded_samples
    );

    packet_decode_status = status;

    /* Validate CRC and packet structure */

    if (status != PACKET_OK)
    {
        test_error = TestError::PacketDecode;

        return false;
    }

    /* Validate session */

    if (meta.session_id != 2U)
    {
        test_error = TestError::Session;

        return false;
    }

    /* Validate packet sequence */

    if (meta.sequence != expected_sequence)
    {
        test_error = TestError::Sequence;

        return false;
    }

    /* Validate sample continuity */

    uint64_t expected_index =
        (uint64_t)expected_sequence * PACKET_SCT_SAMPLES;

    if (meta.first_sample_index != expected_index)
    {
        test_error = TestError::SampleIndex;

        return false;
    }

    /* Validate nominal acquisition timestamp */

    if (meta.first_sample_time_us != expected_index * 250ULL)
    {
        test_error = TestError::Timestamp;

        return false;
    }

    return true;
}


/* ======================================================
   SETUP
====================================================== */

void setup()
{
    Serial.begin(UART_BAUD_RATE);

    if (!SPI_Slave_Init())
    {
        FailTest(TestError::SpiInit);

        return;
    }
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

            if (
                test_started &&
                (uint32_t)(millis() - last_block_ms)
                    >= TEST_IDLE_TIMEOUT_MS
            )
            {
                FailTest(TestError::Timeout);
            }

            break;


        /* ----------------------------------------------
           Complete transaction
        ---------------------------------------------- */

        case SPI_RxStatus::Complete:

            test_started = true;

            last_block_ms = millis();


            /* Validate received SPI packet */

            if (!ValidateBlock(result.data))
            {
                FailTest(test_error);

                break;
            }


            /* Forward original binary packet to PC */

            if (
                Serial.write(
                    result.data,
                    SPI_BLOCK_SIZE
                ) != SPI_BLOCK_SIZE
            )
            {
                FailTest(TestError::UartWrite);

                break;
            }


            valid_blocks++;

            expected_sequence++;


            /* Stop after 600 validated packets */

            if (valid_blocks == TEST_BLOCK_COUNT)
            {
                SPI_Slave_Stop();

                test_finished = true;

                Serial.flush();
            }

            break;


        /* ----------------------------------------------
           Invalid transaction length
        ---------------------------------------------- */

        case SPI_RxStatus::InvalidLength:

            FailTest(TestError::InvalidLength);

            break;


        /* ----------------------------------------------
           SPI driver error
        ---------------------------------------------- */

        case SPI_RxStatus::DriverError:

            FailTest(TestError::SpiDriver);

            break;
    }


    /* Yield execution to FreeRTOS */

    delay(1);
}