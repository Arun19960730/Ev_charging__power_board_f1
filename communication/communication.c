/*
 * System Communication and Configuration Manager
 * Handles flash storage, relay control, 4x INA219 reading, and heartbeat timing.
 */

#include "communication.h"
#include "can_communication.h"
#include "interface_usb.h"
#include "main.h"
#include <string.h>

extern I2C_HandleTypeDef hi2c1;

SystemConfig_t sys_config;
volatile uint32_t heartbeat_timing_ms = 500;

INA219_t ina_sensors[INA_SENSOR_COUNT];
uint8_t ina_detected[INA_SENSOR_COUNT] = {0};
// Standard INA219 7-bit addresses (A1/A0 configurations)
uint8_t ina_addrs[INA_SENSOR_COUNT] = {0x40, 0x41, 0x44, 0x45};

static uint32_t calculate_checksum(const SystemConfig_t *cfg) {
    const uint8_t *p = (const uint8_t*)cfg;
    size_t len = sizeof(SystemConfig_t) - sizeof(uint32_t); // Exclude checksum field itself
    uint32_t sum = 0;
    for (size_t i = 0; i < len; i++) {
        sum = (sum * 31) + p[i];
    }
    return sum;
}

static void set_default_config(void) {
    sys_config.magic = CONFIG_MAGIC;
    sys_config.heartbeat_timing_ms = 500;
    sys_config.relay_states[0] = 0;
    sys_config.relay_states[1] = 0;
    sys_config.relay_states[2] = 0;
    sys_config.auto_water_control = 0; // Default manual USB control
    sys_config.low_limit = 1.33f;
    sys_config.med_limit = 1.121f;
    sys_config.high_limit = 0.005f;
    sys_config.checksum = calculate_checksum(&sys_config);
    heartbeat_timing_ms = sys_config.heartbeat_timing_ms;
}

int load_configuration(void) {
    const SystemConfig_t *flash_cfg = (const SystemConfig_t *)FLASH_CONFIG_PAGE_ADDR;

    if (flash_cfg->magic == CONFIG_MAGIC) {
        uint32_t expected_cs = calculate_checksum(flash_cfg);
        if (expected_cs == flash_cfg->checksum) {
            memcpy(&sys_config, flash_cfg, sizeof(SystemConfig_t));
            heartbeat_timing_ms = sys_config.heartbeat_timing_ms;

            // Apply saved relay states
            relay_set(1, sys_config.relay_states[0]);
            relay_set(2, sys_config.relay_states[1]);
            relay_set(3, sys_config.relay_states[2]);
            return 0;
        }
    }

    set_default_config();
    return -1;
}

int save_configuration(void) {
    // Update config struct before saving
    sys_config.magic = CONFIG_MAGIC;
    sys_config.heartbeat_timing_ms = heartbeat_timing_ms;
    sys_config.relay_states[0] = relay_get(1);
    sys_config.relay_states[1] = relay_get(2);
    sys_config.relay_states[2] = relay_get(3);
    sys_config.checksum = calculate_checksum(&sys_config);

    HAL_FLASH_Unlock();

    FLASH_EraseInitTypeDef eraseInit;
    eraseInit.TypeErase = FLASH_TYPEERASE_PAGES;
    eraseInit.PageAddress = FLASH_CONFIG_PAGE_ADDR;
    eraseInit.NbPages = 1;

    uint32_t pageError = 0;
    if (HAL_FLASHEx_Erase(&eraseInit, &pageError) != HAL_OK) {
        HAL_FLASH_Lock();
        return -1;
    }

    uint32_t words = (sizeof(SystemConfig_t) + 3) / 4;
    const uint32_t *src = (const uint32_t *)&sys_config;

    for (uint32_t i = 0; i < words; i++) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, FLASH_CONFIG_PAGE_ADDR + (i * 4), src[i]) != HAL_OK) {
            HAL_FLASH_Lock();
            return -1;
        }
    }

    HAL_FLASH_Lock();
    return 0;
}

int erase_configuration(void) {
    HAL_FLASH_Unlock();

    FLASH_EraseInitTypeDef eraseInit;
    eraseInit.TypeErase = FLASH_TYPEERASE_PAGES;
    eraseInit.PageAddress = FLASH_CONFIG_PAGE_ADDR;
    eraseInit.NbPages = 1;

    uint32_t pageError = 0;
    HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&eraseInit, &pageError);
    HAL_FLASH_Lock();

    set_default_config();
    relay_set(1, 0);
    relay_set(2, 0);
    relay_set(3, 0);

    return (status == HAL_OK) ? 0 : -1;
}

void system_reboot(void) {
    HAL_Delay(50);
    NVIC_SystemReset();
}

void relay_set(uint8_t index, uint8_t state) {
    GPIO_PinState pin_state = state ? GPIO_PIN_SET : GPIO_PIN_RESET;

    switch (index) {
        case 1:
            HAL_GPIO_WritePin(Relay_1_GPIO_Port, Relay_1_Pin, pin_state);
            sys_config.relay_states[0] = state ? 1 : 0;
            break;
        case 2:
            HAL_GPIO_WritePin(Relay_2_GPIO_Port, Relay_2_Pin, pin_state);
            sys_config.relay_states[1] = state ? 1 : 0;
            break;
        case 3:
            HAL_GPIO_WritePin(Relay_3_GPIO_Port, Relay_3_Pin, pin_state);
            sys_config.relay_states[2] = state ? 1 : 0;
            break;
        default:
            break;
    }
}

uint8_t relay_get(uint8_t index) {
    switch (index) {
        case 1:
            return (HAL_GPIO_ReadPin(Relay_1_GPIO_Port, Relay_1_Pin) == GPIO_PIN_SET) ? 1 : 0;
        case 2:
            return (HAL_GPIO_ReadPin(Relay_2_GPIO_Port, Relay_2_Pin) == GPIO_PIN_SET) ? 1 : 0;
        case 3:
            return (HAL_GPIO_ReadPin(Relay_3_GPIO_Port, Relay_3_Pin) == GPIO_PIN_SET) ? 1 : 0;
        default:
            return 0;
    }
}

void set_heartbeat_timing(uint32_t timing_ms) {
    heartbeat_timing_ms = timing_ms;
    sys_config.heartbeat_timing_ms = timing_ms;
}

uint32_t get_heartbeat_timing(void) {
    return heartbeat_timing_ms;
}

void set_auto_mode(uint8_t enable) {
    sys_config.auto_water_control = enable ? 1 : 0;
}

uint8_t get_auto_mode(void) {
    return sys_config.auto_water_control;
}

void ina_init_all(void) {
    uint8_t found_count = 0;

    // First try the configured default addresses
    for (uint8_t i = 0; i < INA_SENSOR_COUNT; i++) {
        uint8_t addr = ina_addrs[i];
        if (HAL_I2C_IsDeviceReady(&hi2c1, (addr << 1), 2, 20) == HAL_OK) {
            ina_detected[i] = INA219_Init(&ina_sensors[i], &hi2c1, addr);
            if (ina_detected[i]) found_count++;
        } else {
            ina_detected[i] = 0;
        }
    }

    // If some slots are empty, scan full range 0x40 to 0x4F to discover any other connected INA sensors
    if (found_count < INA_SENSOR_COUNT) {
        for (uint8_t addr = 0x40; addr <= 0x4F && found_count < INA_SENSOR_COUNT; addr++) {
            // Check if already assigned
            bool already_used = false;
            for (uint8_t i = 0; i < INA_SENSOR_COUNT; i++) {
                if (ina_detected[i] && ina_addrs[i] == addr) {
                    already_used = true;
                    break;
                }
            }
            if (!already_used && HAL_I2C_IsDeviceReady(&hi2c1, (addr << 1), 2, 20) == HAL_OK) {
                // Find first free slot
                for (uint8_t i = 0; i < INA_SENSOR_COUNT; i++) {
                    if (!ina_detected[i]) {
                        ina_addrs[i] = addr;
                        ina_detected[i] = INA219_Init(&ina_sensors[i], &hi2c1, addr);
                        if (ina_detected[i]) found_count++;
                        break;
                    }
                }
            }
        }
    }
}

bool ina_read_by_address(uint8_t addr_7bit, float *bus_v, float *shunt_mv, float *current_ma, float *power_mw) {
    if (addr_7bit < 0x40 || addr_7bit > 0x4F) return false;

    for (uint8_t i = 0; i < INA_SENSOR_COUNT; i++) {
        if (ina_addrs[i] == addr_7bit) {
            return ina_read_sensor(i, bus_v, shunt_mv, current_ma, power_mw);
        }
    }

    // Assign to a free slot if not already in ina_addrs
    for (uint8_t i = 0; i < INA_SENSOR_COUNT; i++) {
        if (!ina_detected[i]) {
            ina_addrs[i] = addr_7bit;
            return ina_read_sensor(i, bus_v, shunt_mv, current_ma, power_mw);
        }
    }

    return false;
}

bool ina_read_sensor(uint8_t idx, float *bus_v, float *shunt_mv, float *current_ma, float *power_mw) {
    if (idx >= 0x40 && idx <= 0x4F) {
        return ina_read_by_address(idx, bus_v, shunt_mv, current_ma, power_mw);
    }
    if (idx >= INA_SENSOR_COUNT) return false;

    // Check device readiness
    if (!ina_detected[idx]) {
        if (HAL_I2C_IsDeviceReady(&hi2c1, (ina_addrs[idx] << 1), 2, 20) == HAL_OK) {
            ina_detected[idx] = INA219_Init(&ina_sensors[idx], &hi2c1, ina_addrs[idx]);
        }
    }

    if (!ina_detected[idx]) {
        return false;
    }

    uint16_t v_bus_raw = INA219_ReadBusVoltage(&ina_sensors[idx]);
    uint16_t v_shunt_raw = INA219_ReadShuntVolage(&ina_sensors[idx]);
    int16_t curr_raw = INA219_ReadCurrent(&ina_sensors[idx]);

    // Check for I2C errors
    if (HAL_I2C_GetError(&hi2c1) != HAL_I2C_ERROR_NONE) {
        HAL_I2C_DeInit(&hi2c1);
        HAL_Delay(5);
        hi2c1.Instance = I2C1;
        hi2c1.Init.ClockSpeed = 100000;
        hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
        hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
        HAL_I2C_Init(&hi2c1);
        ina_detected[idx] = 0;
        return false;
    }

    *bus_v = (float)v_bus_raw / 1000.0f;
    *shunt_mv = (float)v_shunt_raw;
    *current_ma = (float)curr_raw;
    *power_mw = (*bus_v) * (*current_ma);

    return true;
}

void init_communication(void) {
    load_configuration();
    ina_init_all();
    can_init();
}

void communication_update(void) {
    // 1. Process incoming USB stream and CAN messages
    usb_update();
    can_update();

    // 2. Non-blocking heartbeat LED toggle
    static uint32_t last_heartbeat = 0;
    uint32_t now = HAL_GetTick();

    if (heartbeat_timing_ms > 0 && (now - last_heartbeat >= heartbeat_timing_ms)) {
        last_heartbeat = now;
        HAL_GPIO_TogglePin(HEART_BEAT_GPIO_Port, HEART_BEAT_Pin);
    }

    // 3. Optional auto water sensor logic (only when auto mode is enabled)
    static uint32_t last_sensor_check = 0;
    if (sys_config.auto_water_control && (now - last_sensor_check >= 300)) {
        last_sensor_check = now;
        float v_bus = 0, v_s = 0, cur = 0, pwr = 0;
        if (ina_read_sensor(0, &v_bus, &v_s, &cur, &pwr)) {
            if (v_bus > sys_config.low_limit) {
                relay_set(1, 1);
                relay_set(2, 0);
                relay_set(3, 0);
            } else if (v_bus > sys_config.med_limit) {
                relay_set(1, 0);
                relay_set(2, 1);
                relay_set(3, 0);
            } else if (v_bus > sys_config.high_limit) {
                relay_set(1, 0);
                relay_set(2, 0);
                relay_set(3, 1);
            }
        }
    }
}

