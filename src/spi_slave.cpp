
#include "spi_slave.h"

#include <string.h>

#include "driver/spi_slave.h"
#include "driver/gpio.h"
#include "esp_heap_caps.h"
#include "esp_err.h"

/* -------------------------------------------------
   PIN CONFIGURATION
------------------------------------------------- */

#define SPI_SLAVE_HOST       VSPI_HOST

#define SPI_PIN_SCLK         18
#define SPI_PIN_MOSI         23
#define SPI_PIN_MISO         -1

#define SPI_PIN_CS           27
#define SPI_PIN_READY        26

#define SPI_DMA_CHANNEL      SPI_DMA_CH_AUTO

/* -------------------------------------------------
   CONFIGURATION
------------------------------------------------- */

#define SPI_TRANSFER_BYTES   SPI_BLOCK_SIZE
#define SPI_TRANSFER_BITS    (SPI_TRANSFER_BYTES * 8)

/* -------------------------------------------------
   GLOBAL DATA
------------------------------------------------- */

static uint8_t *rx_buffer = nullptr;

static spi_slave_transaction_t transaction;

static uint32_t received_blocks = 0;

static bool initialized = false;

/* -------------------------------------------------
   INITIALIZE SPI SLAVE
------------------------------------------------- */

bool SPI_Slave_Init()
{
    esp_err_t ret;

    /* READY must remain LOW during initialization */
    pinMode(SPI_PIN_READY, OUTPUT);
    digitalWrite(SPI_PIN_READY, LOW);

    /* Allocate DMA-capable internal memory */
    rx_buffer = (uint8_t*)heap_caps_malloc(
        SPI_TRANSFER_BYTES,
        MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL
    );

    if (rx_buffer == nullptr)
    {
        Serial.println("SPI: RX buffer allocation failed");
        return false;
    }

    memset(rx_buffer, 0, SPI_TRANSFER_BYTES);
    pinMode(SPI_PIN_CS, INPUT_PULLUP);
    pinMode(SPI_PIN_SCLK, INPUT_PULLDOWN);
    pinMode(SPI_PIN_MOSI, INPUT_PULLDOWN);

    /* SPI bus configuration */
    spi_bus_config_t bus_config = {};

    bus_config.mosi_io_num = SPI_PIN_MOSI;
    bus_config.miso_io_num = SPI_PIN_MISO;
    bus_config.sclk_io_num = SPI_PIN_SCLK;

    bus_config.quadwp_io_num = -1;
    bus_config.quadhd_io_num = -1;

    bus_config.max_transfer_sz = SPI_TRANSFER_BYTES;

    /* SPI slave configuration */
    spi_slave_interface_config_t slave_config = {};

    slave_config.spics_io_num = SPI_PIN_CS;
    slave_config.flags = 0;
    slave_config.queue_size = 1;
    slave_config.mode = 1;   // SPI MODE 1

    /* Initialize VSPI as slave with DMA */
    ret = spi_slave_initialize(
        SPI_SLAVE_HOST,
        &bus_config,
        &slave_config,
        SPI_DMA_CHANNEL
    );

    if (ret != ESP_OK)
    {
        Serial.printf(
            "SPI initialization failed: %s\n",
            esp_err_to_name(ret)
        );

        heap_caps_free(rx_buffer);
        rx_buffer = nullptr;

        return false;
    }

    memset(&transaction, 0, sizeof(transaction));

    transaction.length = SPI_TRANSFER_BITS;
    transaction.rx_buffer = rx_buffer;
    transaction.tx_buffer = nullptr;

    initialized = true;

    Serial.println("SPI slave initialized successfully");

    return true;
}

/* -------------------------------------------------
   QUEUE NEXT TRANSACTION
------------------------------------------------- */

static bool SPI_Slave_QueueTransaction()
{
    esp_err_t ret;

    memset(&transaction, 0, sizeof(transaction));

    transaction.length = SPI_TRANSFER_BITS;

    transaction.rx_buffer = rx_buffer;

    /* We only receive data from STM32 */
    transaction.tx_buffer = nullptr;

    ret = spi_slave_queue_trans(
        SPI_SLAVE_HOST,
        &transaction,
        portMAX_DELAY
    );

    if (ret != ESP_OK)
    {
        Serial.printf(
            "SPI queue error: %s\n",
            esp_err_to_name(ret)
        );

        return false;
    }

    /*
     * The transaction is now queued.
     * ESP32 can safely signal READY.
     */
    digitalWrite(SPI_PIN_READY, HIGH);

    return true;
}

/* -------------------------------------------------
   RECEIVE ONE BLOCK
------------------------------------------------- */

bool SPI_Slave_ReceiveBlock()
{
    if (!initialized)
        return false;

    /*
     * Queue transaction before asserting READY.
     */
    if (!SPI_Slave_QueueTransaction())
    {
        digitalWrite(SPI_PIN_READY, LOW);
        return false;
    }

    spi_slave_transaction_t *completed_transaction = nullptr;

    esp_err_t ret = spi_slave_get_trans_result(
        SPI_SLAVE_HOST,
        &completed_transaction,
        portMAX_DELAY
    );  
     /*
     * The transaction has finished.
     * Tell STM32 that the slave is no longer ready.
     */
    digitalWrite(SPI_PIN_READY, LOW);

    if (ret != ESP_OK)
    {
        Serial.printf(
            "SPI receive error: %s\n",
            esp_err_to_name(ret)
        );

        return false;
    }

    if (completed_transaction == nullptr)
        return false;
    Serial.printf("Actual bits: %u | Expected bits: %u\n",
              (unsigned int)completed_transaction->trans_len,
              (unsigned int)SPI_TRANSFER_BITS);
    
    if (completed_transaction->trans_len == 0 ||
    completed_transaction->trans_len > SPI_TRANSFER_BITS)
    {
        Serial.printf(
            "Invalid transfer length: %u bits\n",
            (unsigned int)completed_transaction->trans_len
        );

        return false;
    }

    received_blocks++;

    return true;
}

/* -------------------------------------------------
   BUFFER ACCESS
------------------------------------------------- */

const uint8_t* SPI_Slave_GetBuffer()
{
    return rx_buffer;
}

/* -------------------------------------------------
   STATISTICS
------------------------------------------------- */

uint32_t SPI_Slave_GetReceivedBlocks()
{
    return received_blocks;
}
