#ifndef __COMMUNICATION_H
#define __COMMUNICATION_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "INA219.h"
#include <stdint.h>
#include <stdbool.h>

#define INA_SENSOR_COUNT 4
#define CONFIG_MAGIC 0x4F445256 // 'ODRV'
#define FLASH_CONFIG_PAGE_ADDR 0x0800FC00 // STM32F103 Page 63 (last 1KB of 64KB Flash)

typedef struct {
    uint32_t magic;
    uint32_t heartbeat_timing_ms;
    uint8_t  relay_states[3];
    uint8_t  auto_water_control; // 0 = Manual USB control, 1 = Auto water sensor logic
    float    low_limit;
    float    med_limit;
    float    high_limit;
    uint32_t checksum;
} SystemConfig_t;

extern SystemConfig_t sys_config;
extern volatile uint32_t heartbeat_timing_ms;
extern INA219_t ina_sensors[INA_SENSOR_COUNT];
extern uint8_t ina_detected[INA_SENSOR_COUNT];
extern uint8_t ina_addrs[INA_SENSOR_COUNT];

void init_communication(void);
void communication_update(void);

// Save / Load / Erase / Reboot functions
int save_configuration(void);
int erase_configuration(void);
int load_configuration(void);
void system_reboot(void);

// Relay control (relays 1, 2, 3)
void relay_set(uint8_t index, uint8_t state);
uint8_t relay_get(uint8_t index);

// INA219 4-channel sensor functions
void ina_init_all(void);
bool ina_read_sensor(uint8_t idx, float *bus_v, float *shunt_mv, float *current_ma, float *power_mw);
bool ina_read_by_address(uint8_t addr_7bit, float *bus_v, float *shunt_mv, float *current_ma, float *power_mw);

// Heartbeat timing functions
void set_heartbeat_timing(uint32_t timing_ms);
uint32_t get_heartbeat_timing(void);

// Auto water mode
void set_auto_mode(uint8_t enable);
uint8_t get_auto_mode(void);

#ifdef __cplusplus
}
#endif

#endif /* __COMMUNICATION_H */

