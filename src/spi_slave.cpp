#include "spi_slave.h"

#include <Arduino.h>
#include <string.h>

#include "driver/spi_slave.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_err.h"

#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"


/* ======================================================
   HARDWARE CONFIGURATION
====================================================== */

static constexpr spi_host_device_t SPI_HOST = SPI3_HOST;

static constexpr gpio_num_t PIN_SCLK  = GPIO_NUM_18;
static constexpr gpio_num_t PIN_MOSI  = GPIO_NUM_23;
static constexpr gpio_num_t PIN_CS    = GPIO_NUM_27;
static constexpr gpio_num_t PIN_READY = GPIO_NUM_26;


/* ======================================================
   TRANSACTION CONFIGURATION
====================================================== */

static constexpr size_t RX_CAPACITY =
    SPI_BLOCK_SIZE + 4U;

static constexpr size_t EXPECTED_BITS =
    SPI_BLOCK_SIZE * 8U;

static constexpr size_t CAPACITY_BITS =
    RX_CAPACITY * 8U;

static_assert(
    RX_CAPACITY % 4U == 0U,
    "DMA buffer must be word aligned"
);


/* ======================================================
   DMA BUFFER
====================================================== */

/*
 * Static DMA-capable internal memory.
 *
 * Never access this buffer while a transaction
 * belongs to the ESP-IDF driver.
 */

DMA_ATTR static uint8_t rx_buffer[RX_CAPACITY];

static spi_slave_transaction_t transaction;


/* ======================================================
   DRIVER STATE
====================================================== */

/* Owned by the Arduino loop context. */

static bool initialized = false;
static bool transaction_pending = false;
static bool stopped = false;


/* ======================================================
   INTERRUPT SYNCHRONIZATION
====================================================== */

/*
 * Protect READY authorization between task and
 * interrupt contexts.
 */

static portMUX_TYPE ready_mux =
    portMUX_INITIALIZER_UNLOCKED;

static bool allow_ready = false;


/* ======================================================
   SPI CALLBACKS
====================================================== */

/*
 * Called when the SPI peripheral has been prepared.
 */

static void SPI_OnSetup(
    spi_slave_transaction_t *trans
)
{
    (void)trans;

    portENTER_CRITICAL_ISR(&ready_mux);

    gpio_set_level(
        PIN_READY,
        allow_ready ? 1 : 0
    );

    portEXIT_CRITICAL_ISR(&ready_mux);
}


/*
 * Called when the SPI transaction finishes.
 */

static void SPI_OnComplete(
    spi_slave_transaction_t *trans
)
{
    (void)trans;

    portENTER_CRITICAL_ISR(&ready_mux);

    gpio_set_level(PIN_READY, 0);

    portEXIT_CRITICAL_ISR(&ready_mux);
}


/* ======================================================
   STOP DRIVER
====================================================== */

void SPI_Slave_Stop()
{
    stopped = true;

    portENTER_CRITICAL(&ready_mux);

    allow_ready = false;

    gpio_set_level(PIN_READY, 0);

    portEXIT_CRITICAL(&ready_mux);

    /*
     * An outstanding transaction is not cancelled here.
     *
     * Its descriptor and buffer remain allocated.
     * Recovery requires a coordinated reset.
     */
}


/* ======================================================
   INITIALIZATION
====================================================== */

bool SPI_Slave_Init()
{
    if (initialized || stopped)
    {
        return false;
    }

    /* READY must remain LOW during initialization. */

    pinMode(PIN_READY, OUTPUT);
    digitalWrite(PIN_READY, LOW);

    /* Defined input levels before SPI initialization. */

    pinMode(PIN_CS, INPUT_PULLUP);
    pinMode(PIN_SCLK, INPUT_PULLDOWN);
    pinMode(PIN_MOSI, INPUT_PULLDOWN);


    /* SPI bus configuration */

    spi_bus_config_t bus_config = {};

    bus_config.mosi_io_num = PIN_MOSI;
    bus_config.miso_io_num = -1;
    bus_config.sclk_io_num = PIN_SCLK;

    bus_config.quadwp_io_num = -1;
    bus_config.quadhd_io_num = -1;

    bus_config.data4_io_num = -1;
    bus_config.data5_io_num = -1;
    bus_config.data6_io_num = -1;
    bus_config.data7_io_num = -1;

    bus_config.max_transfer_sz = RX_CAPACITY;

    bus_config.flags = 0;

    /*
     * Do not enable ESP_INTR_FLAG_IRAM.
     * This prototype does not guarantee that the
     * complete callback path is IRAM-safe.
     */

    bus_config.intr_flags = 0;


    /* SPI slave configuration */

    spi_slave_interface_config_t slave_config = {};

    slave_config.spics_io_num = PIN_CS;

    slave_config.flags = 0;

    slave_config.queue_size = 1;

    slave_config.mode = 1;

    slave_config.post_setup_cb = SPI_OnSetup;

    slave_config.post_trans_cb = SPI_OnComplete;


    /* Initialize SPI peripheral with DMA */

    esp_err_t result = spi_slave_initialize(
        SPI_HOST,
        &bus_config,
        &slave_config,
        SPI_DMA_CH_AUTO
    );

    if (result != ESP_OK)
    {
        Serial.printf(
            "SPI init error: %s\r\n",
            esp_err_to_name(result)
        );

        SPI_Slave_Stop();

        return false;
    }


    /* Initialize transaction descriptor */

    memset(
        &transaction,
        0,
        sizeof(transaction)
    );

    transaction_pending = false;

    portENTER_CRITICAL(&ready_mux);

    allow_ready = true;

    portEXIT_CRITICAL(&ready_mux);

    initialized = true;

    return true;
}


/* ======================================================
   NON-BLOCKING RECEPTION
====================================================== */

SPI_RxResult SPI_Slave_Poll()
{
    if (!initialized || stopped)
    {
        return {
            SPI_RxStatus::DriverError,
            nullptr,
            0,
            ESP_ERR_INVALID_STATE
        };
    }


    /* --------------------------------------------------
       Queue a transaction only when none is pending
    -------------------------------------------------- */

    if (!transaction_pending)
    {
        memset(
            &transaction,
            0,
            sizeof(transaction)
        );

        transaction.length = CAPACITY_BITS;

        transaction.rx_buffer = rx_buffer;

        transaction.tx_buffer = nullptr;


        esp_err_t result = spi_slave_queue_trans(
            SPI_HOST,
            &transaction,
            0
        );

        if (result != ESP_OK)
        {
            SPI_Slave_Stop();

            return {
                SPI_RxStatus::DriverError,
                nullptr,
                0,
                result
            };
        }

        transaction_pending = true;
    }


    /* --------------------------------------------------
       Check whether the transaction has finished
    -------------------------------------------------- */

    spi_slave_transaction_t *completed = nullptr;

    esp_err_t result = spi_slave_get_trans_result(
        SPI_HOST,
        &completed,
        0
    );


    /* STM32 has not finished transmitting yet. */

    if (result == ESP_ERR_TIMEOUT)
    {
        return {
            SPI_RxStatus::Pending,
            nullptr,
            0,
            ESP_OK
        };
    }


    /* Unexpected driver failure */

    if (result != ESP_OK)
    {
        SPI_Slave_Stop();

        return {
            SPI_RxStatus::DriverError,
            nullptr,
            0,
            result
        };
    }


    /* Validate returned transaction descriptor */

    if (completed != &transaction)
    {
        SPI_Slave_Stop();

        return {
            SPI_RxStatus::DriverError,
            nullptr,
            0,
            ESP_ERR_INVALID_STATE
        };
    }


    /*
     * DMA buffer ownership returns to the application.
     */

    transaction_pending = false;

    size_t actual_bits = completed->trans_len;


    /* Enforce fixed transaction length */

    if (actual_bits != EXPECTED_BITS)
    {
        SPI_Slave_Stop();

        return {
            SPI_RxStatus::InvalidLength,
            nullptr,
            actual_bits,
            ESP_OK
        };
    }


    /* Successful reception */

    return {
        SPI_RxStatus::Complete,
        rx_buffer,
        actual_bits,
        ESP_OK
    };
}