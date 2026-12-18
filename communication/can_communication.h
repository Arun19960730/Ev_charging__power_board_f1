/*
 * CAN Communication Manager (500 kbps, ODrive v0.5.1 CANSimple-style ID mapping)
 *
 * 11-bit Standard CAN ID = (node_id << 5) | cmd_id
 *   - Upper 6 bits [10:5] : node_id (0..63, default 0)
 *   - Lower 5 bits [4:0]  : cmd_id  (0x00..0x1F)
 *
 * All multi-byte integers and IEEE 754 single-precision floats are little-endian.
 */

#ifndef __CAN_COMMUNICATION_H
#define __CAN_COMMUNICATION_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

#define CAN_DEFAULT_NODE_ID   0U
#define CAN_CMD_ID_MASK       0x1FU
#define CAN_NODE_ID_SHIFT     5U
#define CAN_STD_ID(node, cmd) ((((uint32_t)(node) & 0x3FU) << CAN_NODE_ID_SHIFT) | ((uint32_t)(cmd) & CAN_CMD_ID_MASK))

/* ODrive v0.5.1 CANSimple-style 5-bit Command IDs (0x00..0x1F) */
typedef enum {
    CAN_CMD_ALL_OFF              = 0x00, /* RX: 0B | TX: 2B [switch_mask, relay_mask] */
    CAN_CMD_HEARTBEAT            = 0x01, /* ODrive 0x001 | TX: 8B [sw_mask, rly_mask, ina_mask, auto, hb_ms(u32)] */
    CAN_CMD_ALL_ON               = 0x02, /* RX: 0B | TX: 2B [switch_mask, relay_mask] */
    CAN_CMD_SWITCH_ALL_ON        = 0x03, /* RX: 0B | TX: 1B [switch_mask] */
    CAN_CMD_SWITCH_ALL_OFF       = 0x04, /* RX: 0B | TX: 1B [switch_mask] */
    CAN_CMD_SET_SWITCH_1         = 0x05, /* RX: 1B (0/1) or RTR | TX: 1B [switch_1_status] */
    CAN_CMD_SET_SWITCH_2         = 0x06, /* RX: 1B (0/1) or RTR | TX: 1B [switch_2_status] */
    CAN_CMD_SET_SWITCH_3         = 0x07, /* RX: 1B (0/1) or RTR | TX: 1B [switch_3_status] */
    CAN_CMD_SET_SWITCH_4         = 0x08, /* RX: 1B (0/1) or RTR | TX: 1B [switch_4_status] */
    CAN_CMD_SET_RELAY_1          = 0x09, /* RX: 1B (0/1) or RTR | TX: 1B [relay_1_status] */
    CAN_CMD_SET_RELAY_2          = 0x0A, /* RX: 1B (0/1) or RTR | TX: 1B [relay_2_status] */
    CAN_CMD_SET_RELAY_3          = 0x0B, /* RX: 1B (0/1) or RTR | TX: 1B [relay_3_status] */
    CAN_CMD_GET_GPIO_STATUS      = 0x0C, /* RX: 0B/RTR | TX: 4B [sw_mask, rly_mask, ina1_ok, ina2_ok] */
    CAN_CMD_SET_ALL_SWITCHES     = 0x0D, /* RX: 1B bitmask[3:0] | TX: 1B [switch_mask] */
    CAN_CMD_SET_ALL_RELAYS       = 0x0E, /* RX: 1B bitmask[2:0] | TX: 1B [relay_mask] */
    CAN_CMD_GET_INA_CH1_VI       = 0x0F, /* RX: 0B/RTR | TX: 8B IEEE754 [vbus1, current1] */
    CAN_CMD_GET_INA_CH1_SP       = 0x10, /* RX: 0B/RTR | TX: 8B IEEE754 [vshunt1, power1] */
    CAN_CMD_GET_INA_CH2_VI       = 0x11, /* RX: 0B/RTR | TX: 8B IEEE754 [vbus2, current2] */
    CAN_CMD_GET_INA_CH2_SP       = 0x12, /* RX: 0B/RTR | TX: 8B IEEE754 [vshunt2, power2] */
    CAN_CMD_GET_INA_CH3_VI       = 0x13, /* RX: 0B/RTR | TX: 8B IEEE754 [vbus3, current3] */
    CAN_CMD_GET_INA_CH3_SP       = 0x14, /* RX: 0B/RTR | TX: 8B IEEE754 [vshunt3, power3] */
    CAN_CMD_GET_INA_CH4_VI       = 0x15, /* RX: 0B/RTR | TX: 8B IEEE754 [vbus4, current4] */
    CAN_CMD_REBOOT               = 0x16, /* ODrive 0x016 | RX: 0B | TX: 1B [0x01] then NVIC_SystemReset */
    CAN_CMD_GET_VBUS_VOLTAGE     = 0x17, /* ODrive 0x017 | RX: 0B/RTR | TX: 8B IEEE754 [vbus1, vbus2] */
    CAN_CMD_GET_INA_CH4_SP       = 0x18, /* RX: 0B/RTR | TX: 8B IEEE754 [vshunt4, power4] */
    CAN_CMD_GET_INA_CH5_VI       = 0x19, /* RX: 0B/RTR | TX: 8B IEEE754 [vbus5, current5] */
    CAN_CMD_GET_INA_CH5_SP       = 0x1A, /* RX: 0B/RTR | TX: 8B IEEE754 [vshunt5, power5] */
    CAN_CMD_HEARTBEAT_TIMING     = 0x1B, /* RX: 4B u32 (or RTR/0B) | TX: 4B [heartbeat_timing_ms] */
    CAN_CMD_AUTO_MODE            = 0x1C, /* RX: 1B (0/1) or RTR/0B | TX: 1B [auto_water_control] */
    CAN_CMD_GET_USB_STATS        = 0x1D, /* RX: 0B/RTR | TX: 8B [rx_cnt(u32), tx_cnt(u32)] */
    CAN_CMD_SAVE_CONFIG          = 0x1E, /* RX: 0B | TX: 1B [0=OK, 0xFF=ERR] */
    CAN_CMD_ERASE_CONFIG         = 0x1F  /* RX: 0B | TX: 1B [0=OK, 0xFF=ERR] */
} CAN_CmdId_t;

typedef struct {
    uint32_t rx_cnt;
    uint32_t tx_cnt;
    uint32_t tx_drop_cnt;
    uint32_t rx_overrun_cnt;
} CANStats_t;

extern CANStats_t can_stats_;
extern uint8_t can_node_id;

bool can_init(void);
void can_update(void);
void can_set_node_id(uint8_t node_id);
uint8_t can_get_node_id(void);

bool can_send_frame(uint8_t cmd_id, const uint8_t *data, uint8_t dlc);
bool can_send_heartbeat(void);

/* IEEE 754 single-precision (32-bit little-endian) float serialization helpers */
void can_pack_float_ieee754(uint8_t *dst, float value);
float can_unpack_float_ieee754(const uint8_t *src);

#ifdef __cplusplus
}
#endif

#endif /* __CAN_COMMUNICATION_H */
