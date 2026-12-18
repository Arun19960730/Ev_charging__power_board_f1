/*
 * CAN Communication Implementation (500 kbps, ODrive v0.5.1 CANSimple-style)
 * Handles CAN filter setup, RX FIFO0 ISR buffering, main-loop command dispatch,
 * IEEE 754 float packing, and response frame transmission.
 */

#include "can_communication.h"
#include "communication.h"
#include "interface_usb.h"
#include <string.h>

_Static_assert(sizeof(float) == 4, "IEEE 754 single-precision float must be 4 bytes");

#define CAN_RX_QUEUE_SIZE 16U

typedef struct {
    uint32_t std_id;
    uint8_t  rtr;
    uint8_t  dlc;
    uint8_t  data[8];
} CANRxMsg_t;

extern CAN_HandleTypeDef hcan;

CANStats_t can_stats_ = {0};
uint8_t can_node_id = CAN_DEFAULT_NODE_ID;

static volatile CANRxMsg_t rx_queue[CAN_RX_QUEUE_SIZE];
static volatile uint8_t rx_head = 0;
static volatile uint8_t rx_tail = 0;

void can_pack_float_ieee754(uint8_t *dst, float value) {
    uint32_t raw = 0;
    memcpy(&raw, &value, sizeof(raw));
    dst[0] = (uint8_t)(raw & 0xFFU);
    dst[1] = (uint8_t)((raw >> 8) & 0xFFU);
    dst[2] = (uint8_t)((raw >> 16) & 0xFFU);
    dst[3] = (uint8_t)((raw >> 24) & 0xFFU);
}

float can_unpack_float_ieee754(const uint8_t *src) {
    uint32_t raw = ((uint32_t)src[0]) |
                   ((uint32_t)src[1] << 8) |
                   ((uint32_t)src[2] << 16) |
                   ((uint32_t)src[3] << 24);
    float value = 0.0f;
    memcpy(&value, &raw, sizeof(value));
    return value;
}

static void pack_u32_le(uint8_t *dst, uint32_t value) {
    dst[0] = (uint8_t)(value & 0xFFU);
    dst[1] = (uint8_t)((value >> 8) & 0xFFU);
    dst[2] = (uint8_t)((value >> 16) & 0xFFU);
    dst[3] = (uint8_t)((value >> 24) & 0xFFU);
}

static uint32_t unpack_u32_le(const uint8_t *src) {
    return ((uint32_t)src[0]) |
           ((uint32_t)src[1] << 8) |
           ((uint32_t)src[2] << 16) |
           ((uint32_t)src[3] << 24);
}

static uint8_t get_switch_mask(void) {
    uint8_t mask = 0;
    if (GPIO_IS_ON(GPIOA, CSW1_Pin)) mask |= (1U << 0);
    if (GPIO_IS_ON(GPIOB, CSW2_Pin)) mask |= (1U << 1);
    if (GPIO_IS_ON(GPIOB, DSW3_Pin)) mask |= (1U << 2);
    if (GPIO_IS_ON(GPIOB, DSW4_Pin)) mask |= (1U << 3);
    switch_1_status = (mask & (1U << 0)) != 0U;
    switch_2_status = (mask & (1U << 1)) != 0U;
    switch_3_status = (mask & (1U << 2)) != 0U;
    switch_4_status = (mask & (1U << 3)) != 0U;
    return mask;
}

static uint8_t get_relay_mask(void) {
    uint8_t mask = 0;
    if (relay_get(1)) mask |= (1U << 0);
    if (relay_get(2)) mask |= (1U << 1);
    if (relay_get(3)) mask |= (1U << 2);
    relay_1_status = (mask & (1U << 0)) != 0U;
    relay_2_status = (mask & (1U << 1)) != 0U;
    relay_3_status = (mask & (1U << 2)) != 0U;
    return mask;
}

static uint8_t get_ina_status_mask(void) {
    uint8_t mask = 0;
    for (uint8_t i = 0; i < INA_SENSOR_COUNT; i++) {
        if (ina_detected[i]) mask |= (uint8_t)(1U << i);
    }
    if (INA219_status1) mask |= (1U << 4);
    if (INA219_status2) mask |= (1U << 5);
    return mask;
}

static void set_switch_pin(uint8_t switch_idx, uint8_t enable) {
    GPIO_PinState state = enable ? GPIO_PIN_RESET : GPIO_PIN_SET; /* Active-low */
    switch (switch_idx) {
        case 1: HAL_GPIO_WritePin(GPIOA, CSW1_Pin, state); break;
        case 2: HAL_GPIO_WritePin(GPIOB, CSW2_Pin, state); break;
        case 3: HAL_GPIO_WritePin(GPIOB, DSW3_Pin, state); break;
        case 4: HAL_GPIO_WritePin(GPIOB, DSW4_Pin, state); break;
        default: break;
    }
}

static bool send_two_floats(uint8_t cmd_id, float f0, float f1) {
    uint8_t tx[8];
    can_pack_float_ieee754(&tx[0], f0);
    can_pack_float_ieee754(&tx[4], f1);
    return can_send_frame(cmd_id, tx, 8U);
}

bool can_init(void) {
    CAN_FilterTypeDef filter = {0};
    filter.FilterBank = 0;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = 0x0000;
    filter.FilterIdLow = 0x0000;
    filter.FilterMaskIdHigh = 0x0000;
    filter.FilterMaskIdLow = 0x0000;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation = CAN_FILTER_ENABLE;
    filter.SlaveStartFilterBank = 14;

    if (HAL_CAN_ConfigFilter(&hcan, &filter) != HAL_OK) {
        return false;
    }
    if (HAL_CAN_Start(&hcan) != HAL_OK) {
        return false;
    }
    if (HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) {
        return false;
    }
    return true;
}

void can_set_node_id(uint8_t node_id) {
    can_node_id = (uint8_t)(node_id & 0x3FU);
}

uint8_t can_get_node_id(void) {
    return can_node_id;
}

bool can_send_frame(uint8_t cmd_id, const uint8_t *data, uint8_t dlc) {
    if (dlc > 8U) return false;

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 0U) {
        can_stats_.tx_drop_cnt++;
        return false;
    }

    CAN_TxHeaderTypeDef tx_header = {0};
    tx_header.StdId = CAN_STD_ID(can_node_id, cmd_id);
    tx_header.ExtId = 0U;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = dlc;
    tx_header.TransmitGlobalTime = DISABLE;

    uint8_t tx_buf[8] = {0};
    if (data != NULL && dlc > 0U) {
        memcpy(tx_buf, data, dlc);
    }

    uint32_t tx_mailbox = 0;
    if (HAL_CAN_AddTxMessage(&hcan, &tx_header, tx_buf, &tx_mailbox) != HAL_OK) {
        can_stats_.tx_drop_cnt++;
        return false;
    }

    can_stats_.tx_cnt++;
    return true;
}

bool can_send_heartbeat(void) {
    uint8_t tx[8];
    tx[0] = get_switch_mask();
    tx[1] = get_relay_mask();
    tx[2] = get_ina_status_mask();
    tx[3] = get_auto_mode() ? 1U : 0U;
    pack_u32_le(&tx[4], get_heartbeat_timing());
    return can_send_frame(CAN_CMD_HEARTBEAT, tx, 8U);
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan_ptr) {
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];

    while (HAL_CAN_GetRxFifoFillLevel(hcan_ptr, CAN_RX_FIFO0) > 0U) {
        if (HAL_CAN_GetRxMessage(hcan_ptr, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK) {
            break;
        }
        can_stats_.rx_cnt++;

        if (rx_header.IDE != CAN_ID_STD) {
            continue;
        }

        uint8_t next_head = (uint8_t)((rx_head + 1U) % CAN_RX_QUEUE_SIZE);
        if (next_head == rx_tail) {
            can_stats_.rx_overrun_cnt++;
            continue;
        }

        rx_queue[rx_head].std_id = rx_header.StdId;
        rx_queue[rx_head].rtr = (rx_header.RTR == CAN_RTR_REMOTE) ? 1U : 0U;
        rx_queue[rx_head].dlc = (uint8_t)((rx_header.DLC <= 8U) ? rx_header.DLC : 8U);
        memcpy((void *)rx_queue[rx_head].data, rx_data, rx_queue[rx_head].dlc);
        rx_head = next_head;
    }
}

static void process_can_message(const CANRxMsg_t *msg) {
    uint8_t target_node = (uint8_t)((msg->std_id >> CAN_NODE_ID_SHIFT) & 0x3FU);
    if (target_node != can_node_id) {
        return;
    }

    uint8_t cmd_id = (uint8_t)(msg->std_id & CAN_CMD_ID_MASK);
    uint8_t tx[8] = {0};

    switch (cmd_id) {
        case CAN_CMD_ALL_OFF:
            if (!msg->rtr) {
                all_off();
            }
            tx[0] = get_switch_mask();
            tx[1] = get_relay_mask();
            can_send_frame(cmd_id, tx, 2U);
            break;

        case CAN_CMD_HEARTBEAT:
            can_send_heartbeat();
            break;

        case CAN_CMD_ALL_ON:
            if (!msg->rtr) {
                all_on();
            }
            tx[0] = get_switch_mask();
            tx[1] = get_relay_mask();
            can_send_frame(cmd_id, tx, 2U);
            break;

        case CAN_CMD_SWITCH_ALL_ON:
            if (!msg->rtr) {
                switch_on();
            }
            tx[0] = get_switch_mask();
            can_send_frame(cmd_id, tx, 1U);
            break;

        case CAN_CMD_SWITCH_ALL_OFF:
            if (!msg->rtr) {
                switch_off();
            }
            tx[0] = get_switch_mask();
            can_send_frame(cmd_id, tx, 1U);
            break;

        case CAN_CMD_SET_SWITCH_1:
        case CAN_CMD_SET_SWITCH_2:
        case CAN_CMD_SET_SWITCH_3:
        case CAN_CMD_SET_SWITCH_4: {
            uint8_t sw_id = (uint8_t)(cmd_id - CAN_CMD_SET_SWITCH_1 + 1U);
            if (!msg->rtr && msg->dlc >= 1U) {
                set_switch_pin(sw_id, msg->data[0] ? 1U : 0U);
            }
            tx[0] = (get_switch_mask() >> (sw_id - 1U)) & 0x01U;
            can_send_frame(cmd_id, tx, 1U);
            break;
        }

        case CAN_CMD_SET_RELAY_1:
        case CAN_CMD_SET_RELAY_2:
        case CAN_CMD_SET_RELAY_3: {
            uint8_t rly_id = (uint8_t)(cmd_id - CAN_CMD_SET_RELAY_1 + 1U);
            if (!msg->rtr && msg->dlc >= 1U) {
                relay_set(rly_id, msg->data[0] ? 1U : 0U);
            }
            tx[0] = (get_relay_mask() >> (rly_id - 1U)) & 0x01U;
            can_send_frame(cmd_id, tx, 1U);
            break;
        }

        case CAN_CMD_GET_GPIO_STATUS:
            tx[0] = get_switch_mask();
            tx[1] = get_relay_mask();
            tx[2] = INA219_status1 ? 1U : 0U;
            tx[3] = INA219_status2 ? 1U : 0U;
            can_send_frame(cmd_id, tx, 4U);
            break;

        case CAN_CMD_SET_ALL_SWITCHES:
            if (!msg->rtr && msg->dlc >= 1U) {
                for (uint8_t i = 0; i < 4U; i++) {
                    set_switch_pin((uint8_t)(i + 1U), (msg->data[0] >> i) & 0x01U);
                }
            }
            tx[0] = get_switch_mask();
            can_send_frame(cmd_id, tx, 1U);
            break;

        case CAN_CMD_SET_ALL_RELAYS:
            if (!msg->rtr && msg->dlc >= 1U) {
                for (uint8_t i = 0; i < 3U; i++) {
                    relay_set((uint8_t)(i + 1U), (msg->data[0] >> i) & 0x01U);
                }
            }
            tx[0] = get_relay_mask();
            can_send_frame(cmd_id, tx, 1U);
            break;

        case CAN_CMD_GET_INA_CH1_VI:
            send_two_floats(cmd_id, vbus1, current1);
            break;

        case CAN_CMD_GET_INA_CH1_SP:
            send_two_floats(cmd_id, vshunt1, power1);
            break;

        case CAN_CMD_GET_INA_CH2_VI:
            send_two_floats(cmd_id, vbus2, current2);
            break;

        case CAN_CMD_GET_INA_CH2_SP:
            send_two_floats(cmd_id, vshunt2, power2);
            break;

        case CAN_CMD_GET_INA_CH3_VI:
            send_two_floats(cmd_id, vbus3, current3);
            break;

        case CAN_CMD_GET_INA_CH3_SP:
            send_two_floats(cmd_id, vshunt3, power3);
            break;

        case CAN_CMD_GET_INA_CH4_VI:
            send_two_floats(cmd_id, vbus4, current4);
            break;

        case CAN_CMD_REBOOT:
            if (!msg->rtr) {
                tx[0] = 0x01U;
                can_send_frame(cmd_id, tx, 1U);
                system_reboot();
            }
            break;

        case CAN_CMD_GET_VBUS_VOLTAGE:
            send_two_floats(cmd_id, vbus1, vbus2);
            break;

        case CAN_CMD_GET_INA_CH4_SP:
            send_two_floats(cmd_id, vshunt4, power4);
            break;

        case CAN_CMD_GET_INA_CH5_VI:
            send_two_floats(cmd_id, vbus5, current5);
            break;

        case CAN_CMD_GET_INA_CH5_SP:
            send_two_floats(cmd_id, vshunt5, power5);
            break;

        case CAN_CMD_HEARTBEAT_TIMING:
            if (!msg->rtr && msg->dlc >= 4U) {
                set_heartbeat_timing(unpack_u32_le(msg->data));
            }
            pack_u32_le(tx, get_heartbeat_timing());
            can_send_frame(cmd_id, tx, 4U);
            break;

        case CAN_CMD_AUTO_MODE:
            if (!msg->rtr && msg->dlc >= 1U) {
                set_auto_mode(msg->data[0] ? 1U : 0U);
            }
            tx[0] = get_auto_mode() ? 1U : 0U;
            can_send_frame(cmd_id, tx, 1U);
            break;

        case CAN_CMD_GET_USB_STATS:
            pack_u32_le(&tx[0], usb_stats_.rx_cnt);
            pack_u32_le(&tx[4], usb_stats_.tx_cnt);
            can_send_frame(cmd_id, tx, 8U);
            break;

        case CAN_CMD_SAVE_CONFIG:
            if (!msg->rtr) {
                tx[0] = (save_configuration() == 0) ? 0x00U : 0xFFU;
                can_send_frame(cmd_id, tx, 1U);
            }
            break;

        case CAN_CMD_ERASE_CONFIG:
            if (!msg->rtr) {
                tx[0] = (erase_configuration() == 0) ? 0x00U : 0xFFU;
                can_send_frame(cmd_id, tx, 1U);
            }
            break;

        default:
            break;
    }
}

void can_update(void) {
    while (rx_tail != rx_head) {
        CANRxMsg_t msg;
        msg.std_id = rx_queue[rx_tail].std_id;
        msg.rtr = rx_queue[rx_tail].rtr;
        msg.dlc = rx_queue[rx_tail].dlc;
        memcpy(msg.data, (const void *)rx_queue[rx_tail].data, msg.dlc);
        rx_tail = (uint8_t)((rx_tail + 1U) % CAN_RX_QUEUE_SIZE);

        process_can_message(&msg);
    }

    static uint32_t last_can_hb = 0;
    uint32_t now = HAL_GetTick();
    if (heartbeat_timing_ms > 0U && (now - last_can_hb >= heartbeat_timing_ms)) {
        last_can_hb = now;
        can_send_heartbeat();
    }
}
