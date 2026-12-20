#ifndef PUMP_PACKET_H
#define PUMP_PACKET_H
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#ifdef __cplusplus
extern "C" {
#endif
#define PACKET_SIZE 1024U
#define PACKET_HEADER_SIZE 32U
#define PACKET_CRC_OFFSET 1020U
#define PACKET_MAGIC 0x504CU
#define PACKET_VERSION 1U
#define PACKET_TYPE_SCT 1U
#define PACKET_SCT_SAMPLES 400U
#define PACKET_SCT_PAYLOAD_SIZE 800U
/* Bench protocol: nominal microsecond timestamp, not a synchronized clock. */
typedef struct {
    uint32_t session_id;
    uint32_t sequence;
    uint64_t first_sample_index;
    uint64_t first_sample_time_us;
} PacketSctMeta;
typedef enum {
    PACKET_OK = 0,
    PACKET_ERR_ARGUMENT,
    PACKET_ERR_LENGTH,
    PACKET_ERR_HEADER,
    PACKET_ERR_CRC,
    PACKET_ERR_PADDING,
    PACKET_ERR_SAMPLE
} PacketStatus;
uint32_t Packet_Crc32(const uint8_t *data, size_t length);
/* Call with nonoverlapping buffers. All samples must be 12-bit ADC counts. */
bool Packet_EncodeSct(uint8_t *out, size_t out_size,
                      const PacketSctMeta *meta, const uint16_t *samples);
/* Output objects are valid only on PACKET_OK; samples must hold 400 entries. */
PacketStatus Packet_DecodeSct(const uint8_t *in, size_t in_size,
                              PacketSctMeta *meta, uint16_t *samples);
#ifdef __cplusplus
}
#endif
#endif
