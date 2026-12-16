/*
 * ASCII Protocol Implementation
 * Modeled after ODrive Firmware communication/ascii_protocol.cpp
 */

#include "ascii_protocol.h"
#include "interface_usb.h"
#include "communication.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

typedef struct {
    const char *name;
    const float *ptr;
} FloatVarEntry_t;

typedef struct {
    const char *name;
    const bool *ptr;
} BoolVarEntry_t;

typedef struct {
    const char *name;
    void (*fn)(void);
} FuncActionEntry_t;

typedef struct {
    const char *name;
    GPIO_TypeDef *port;
    uint16_t pin;
    GPIO_PinState state;
} GpioActionEntry_t;

typedef struct {
    const char *name;
    GPIO_TypeDef *port;
    uint16_t pin;
    bool *var_ptr;
} GpioStatusEntry_t;

static const FloatVarEntry_t float_vars[] = {
    {"vbus1",    &vbus1},    {"vshunt1",  &vshunt1},  {"current1", &current1}, {"power1", &power1},
    {"vbus2",    &vbus2},    {"vshunt2",  &vshunt2},  {"current2", &current2}, {"power2", &power2},
    {"vbus3",    &vbus3},    {"vshunt3",  &vshunt3},  {"current3", &current3}, {"power3", &power3},
    {"vbus4",    &vbus4},    {"vshunt4",  &vshunt4},  {"current4", &current4}, {"power4", &power4},
    {"vbus5",    &vbus5},    {"vshunt5",  &vshunt5},  {"current5", &current5}, {"power5", &power5},
};

static const BoolVarEntry_t bool_vars[] = {
    {"INA219_status1", &INA219_status1},
    {"INA219_status2", &INA219_status2},
};

static const FuncActionEntry_t func_actions[] = {
    {"all_off",    all_off},
    {"all_on",     all_on},
    {"switch_on",  switch_on},
    {"switch_off", switch_off},
};

static const GpioActionEntry_t gpio_actions[] = {
    {"switch_1_on",  GPIOA, CSW1_Pin,    GPIO_PIN_RESET},
    {"switch_1_off", GPIOA, CSW1_Pin,    GPIO_PIN_SET},
    {"switch_2_on",  GPIOB, CSW2_Pin,    GPIO_PIN_RESET},
    {"switch_2_off", GPIOB, CSW2_Pin,    GPIO_PIN_SET},
    {"switch_3_on",  GPIOB, DSW3_Pin,    GPIO_PIN_RESET},
    {"switch_3_off", GPIOB, DSW3_Pin,    GPIO_PIN_SET},
    {"switch_4_on",  GPIOB, DSW4_Pin,    GPIO_PIN_RESET},
    {"switch_4_off", GPIOB, DSW4_Pin,    GPIO_PIN_SET},
    {"relay_1_on",   GPIOB, Relay_1_Pin, GPIO_PIN_RESET},
    {"relay_1_off",  GPIOB, Relay_1_Pin, GPIO_PIN_SET},
    {"relay_2_on",   GPIOA, Relay_2_Pin, GPIO_PIN_RESET},
    {"relay_2_off",  GPIOA, Relay_2_Pin, GPIO_PIN_SET},
    {"relay_3_on",   GPIOA, Relay_3_Pin, GPIO_PIN_RESET},
    {"relay_3_off",  GPIOA, Relay_3_Pin, GPIO_PIN_SET},
};

static const GpioStatusEntry_t gpio_status_vars[] = {
    {"switch_1_status", GPIOA, CSW1_Pin,    &switch_1_status},
    {"switch_2_status", GPIOB, CSW2_Pin,    &switch_2_status},
    {"switch_3_status", GPIOB, DSW3_Pin,    &switch_3_status},
    {"switch_4_status", GPIOB, DSW4_Pin,    &switch_4_status},
    {"relay_1_status",  GPIOB, Relay_1_Pin, &relay_1_status},
    {"relay_2_status",  GPIOA, Relay_2_Pin, &relay_2_status},
    {"relay_3_status",  GPIOA, Relay_3_Pin, &relay_3_status},
};

static void respond_float_var(bool use_checksum, const char *name, float val) {
    if (!(val == val)) {
        respond(use_checksum, "%s=nan", name);
        return;
    }
    bool neg = (val < 0.0f);
    float abs_val = neg ? -val : val;
    if (abs_val > 2000000.0f) {
        if (abs_val > 2147483000.0f) {
            respond(use_checksum, "%s=%soverflow", name, neg ? "-" : "");
        } else {
            respond(use_checksum, "%s=%s%ld", name, neg ? "-" : "", (long)abs_val);
        }
        return;
    }
    int32_t scaled = (int32_t)(abs_val * 1000.0f + 0.5f);
    respond(use_checksum, "%s=%s%ld.%03ld", name, neg ? "-" : "",
            (long)(scaled / 1000), (long)(scaled % 1000));
}

static bool try_respond_variable(bool use_checksum, const char *name) {
    for (size_t i = 0; i < sizeof(float_vars) / sizeof(float_vars[0]); i++) {
        if (strcmp(name, float_vars[i].name) == 0) {
            respond_float_var(use_checksum, float_vars[i].name, *float_vars[i].ptr);
            return true;
        }
    }
    for (size_t i = 0; i < sizeof(bool_vars) / sizeof(bool_vars[0]); i++) {
        if (strcmp(name, bool_vars[i].name) == 0) {
            respond(use_checksum, "%s=%u", bool_vars[i].name, (*bool_vars[i].ptr) ? 1U : 0U);
            return true;
        }
    }
    for (size_t i = 0; i < sizeof(gpio_status_vars) / sizeof(gpio_status_vars[0]); i++) {
        if (strcmp(name, gpio_status_vars[i].name) == 0) {
            bool is_on = GPIO_IS_ON(gpio_status_vars[i].port, gpio_status_vars[i].pin);
            *gpio_status_vars[i].var_ptr = is_on;
            respond(use_checksum, "%s=%s", gpio_status_vars[i].name, is_on ? "ON" : "OFF");
            return true;
        }
    }
    return false;
}

static bool try_execute_action(bool use_checksum, const char *cmd_str) {
    char name[MAX_LINE_LENGTH + 1];
    strncpy(name, cmd_str, sizeof(name) - 1);
    name[sizeof(name) - 1] = '\0';

    size_t len = strlen(name);
    if (len >= 2 && name[len - 2] == '(' && name[len - 1] == ')') {
        name[len - 2] = '\0';
    }

    for (size_t i = 0; i < sizeof(func_actions) / sizeof(func_actions[0]); i++) {
        if (strcmp(name, func_actions[i].name) == 0) {
            func_actions[i].fn();
            respond(use_checksum, "%s = ok", func_actions[i].name);
            return true;
        }
    }
    for (size_t i = 0; i < sizeof(gpio_actions) / sizeof(gpio_actions[0]); i++) {
        if (strcmp(name, gpio_actions[i].name) == 0) {
            HAL_GPIO_WritePin(gpio_actions[i].port, gpio_actions[i].pin, gpio_actions[i].state);
            respond(use_checksum, "%s = ok", gpio_actions[i].name);
            return true;
        }
    }
    return false;
}

void ASCII_protocol_process_line(const uint8_t* buffer, size_t len) {
    // Scan line to find beginning of checksum and prune comment
    uint8_t checksum = 0;
    size_t checksum_start = (size_t)-1;
    for (size_t i = 0; i < len; ++i) {
        if (buffer[i] == ';') { // ';' is comment start char
            len = i;
            break;
        }
        if (checksum_start > i) {
            if (buffer[i] == '*') {
                checksum_start = i + 1;
            } else {
                checksum ^= buffer[i];
            }
        }
    }

    // Trim trailing whitespace
    while (len > 0 && (buffer[len - 1] == ' ' || buffer[len - 1] == '\t' ||
                       buffer[len - 1] == '\r' || buffer[len - 1] == '\n')) {
        len--;
    }

    if (len == 0) return;

    // Copy into local null-terminated buffer
    char cmd[MAX_LINE_LENGTH + 1];
    if (len > MAX_LINE_LENGTH) len = MAX_LINE_LENGTH;
    memcpy(cmd, buffer, len);
    cmd[len] = '\0';

    // Optional checksum validation
    bool use_checksum = (checksum_start < len);
    if (use_checksum) {
        unsigned int received_checksum = 0;
        int numscan = sscanf((const char *)cmd + checksum_start, "%u", &received_checksum);
        if ((numscan < 1) || (received_checksum != checksum)) {
            respond(false, "checksum mismatch");
            return;
        }
        len = checksum_start - 1;
        while (len > 0 && cmd[len - 1] == ' ') len--;
        cmd[len] = '\0';
    }

    // Skip leading whitespace
    char *p = cmd;
    while (*p == ' ' || *p == '\t') p++;
    if (*p == '\0') return;

    // --- Command Handling ---

    // 1. Help: 'h' or "help"
    if (strcmp(p, "h") == 0 || strcmp(p, "help") == 0) {
        respond(use_checksum, "=== USB ASCII Protocol Help ===");
        respond(use_checksum, "Save Config:   ss  OR  save");
        respond(use_checksum, "Erase Config:  se");
        respond(use_checksum, "Reboot System: sr  OR  reboot");
        respond(use_checksum, "Relay Control: relay <1..3> <0|1>  (e.g. relay 1 1)");
        respond(use_checksum, "Relay Status:  relay  OR  relay status  OR  r relay");
        respond(use_checksum, "Read INA:      ina  OR  ina <1..4>  OR  r ina");
        respond(use_checksum, "Heartbeat Set: heartbeat <ms>  OR  w heartbeat <ms>");
        respond(use_checksum, "Heartbeat Get: heartbeat  OR  r heartbeat");
        respond(use_checksum, "ODrive Props:  r <property>  |  w <property> <val>");
        respond(use_checksum, "Properties:    relay1..3, relay, heartbeat, auto, stats, ina");
        respond(use_checksum, "Vars:          vbus1..5, vshunt1..5, current1..5, power1..5, INA219_status1..2");
        respond(use_checksum, "Functions:     all_off, all_on, switch_on, switch_off");
        respond(use_checksum, "Controls:      switch_1..4_on/off, relay_1..3_on/off");
        respond(use_checksum, "Status Vars:   switch_1..4_status, relay_1..3_status");
        return;
    }

    // 1b. Direct variable read & function/GPIO macro execution
    if (try_respond_variable(use_checksum, p) || try_execute_action(use_checksum, p)) {
        return;
    }

    // 2. System Commands: ss, se, sr
    if (p[0] == 's') {
        if (p[1] == 's') { // Save configuration
            if (save_configuration() == 0) {
                respond(use_checksum, "Configuration saved to flash");
            } else {
                respond(use_checksum, "Error: Failed to save configuration");
            }
            return;
        } else if (p[1] == 'e') { // Erase configuration
            if (erase_configuration() == 0) {
                respond(use_checksum, "Configuration erased, defaults restored");
            } else {
                respond(use_checksum, "Error: Failed to erase configuration");
            }
            return;
        } else if (p[1] == 'r') { // Reboot
            respond(use_checksum, "Rebooting system...");
            system_reboot();
            return;
        }
    }

    // Direct save / reboot commands
    if (strcmp(p, "save") == 0) {
        if (save_configuration() == 0) {
            respond(use_checksum, "Configuration saved to flash");
        } else {
            respond(use_checksum, "Error: Failed to save configuration");
        }
        return;
    }
    if (strcmp(p, "reboot") == 0) {
        respond(use_checksum, "Rebooting system...");
        system_reboot();
        return;
    }

    // 3. Relay control & status: "relay"
    if (strncmp(p, "relay", 5) == 0 && (p[5] == '\0' || p[5] == ' ' || p[5] == '\t')) {
        char *arg = p + 5;
        while (*arg == ' ' || *arg == '\t') arg++;

        if (*arg == '\0' || strcmp(arg, "status") == 0) {
            // Feedback all 3 relay statuses
            respond(use_checksum, "Relay 1: %s, Relay 2: %s, Relay 3: %s",
                    relay_get(1) ? "ON" : "OFF",
                    relay_get(2) ? "ON" : "OFF",
                    relay_get(3) ? "ON" : "OFF");
            return;
        } else {
            unsigned int r_id = 0, r_val = 0;
            if (sscanf(arg, "%u %u", &r_id, &r_val) == 2) {
                if (r_id >= 1 && r_id <= 3) {
                    relay_set((uint8_t)r_id, (uint8_t)(r_val ? 1 : 0));
                    respond(use_checksum, "Relay %u set to %s", r_id, r_val ? "ON" : "OFF");
                } else {
                    respond(use_checksum, "invalid relay index %u (must be 1..3)", r_id);
                }
                return;
            } else {
                respond(use_checksum, "invalid command format (usage: relay <1..3> <0|1>)");
                return;
            }
        }
    }

    // 4. Heartbeat: "heartbeat [timing_ms]"
    if (strncmp(p, "heartbeat", 9) == 0 && (p[9] == '\0' || p[9] == ' ' || p[9] == '\t')) {
        char *arg = p + 9;
        while (*arg == ' ' || *arg == '\t') arg++;
        if (*arg == '\0') {
            respond(use_checksum, "Heartbeat timing: %lu ms", get_heartbeat_timing());
        } else {
            unsigned int ms = 0;
            if (sscanf(arg, "%u", &ms) == 1) {
                set_heartbeat_timing((uint32_t)ms);
                respond(use_checksum, "Heartbeat timing set to %lu ms", (uint32_t)ms);
            } else {
                respond(use_checksum, "invalid heartbeat value");
            }
        }
        return;
    }

    // 5. INA sensor reading: "ina [1..4]"
    if (strncmp(p, "ina", 3) == 0 && (p[3] == '\0' || p[3] == ' ' || p[3] == '\t')) {
        char *arg = p + 3;
        while (*arg == ' ' || *arg == '\t') arg++;

        if (*arg == '\0') {
            // Read all 4 INA sensors
            respond(use_checksum, "--- 4-Channel INA219 Sensor Readings ---");
            for (uint8_t i = 0; i < INA_SENSOR_COUNT; i++) {
                float v_bus = 0.0f, v_shunt = 0.0f, current_ma = 0.0f, power_mw = 0.0f;
                if (ina_read_sensor(i, &v_bus, &v_shunt, &current_ma, &power_mw)) {
                    int v_int = (int)v_bus;
                    int v_dec = (int)((v_bus - v_int) * 100.0f);
                    if (v_dec < 0) v_dec = -v_dec;

                    int i_int = (int)current_ma;
                    int p_int = (int)power_mw;

                    respond(use_checksum, "INA[%u] (0x%02X): Bus: %d.%02dV | Shunt: %d mV | Current: %d mA | Power: %d mW",
                            i + 1, ina_addrs[i], v_int, v_dec, (int)v_shunt, i_int, p_int);
                } else {
                    respond(use_checksum, "INA[%u] (0x%02X): Disconnected / Not detected", i + 1, ina_addrs[i]);
                }
            }
            return;
        } else {
            unsigned int sensor_id = 0;
            if (sscanf(arg, "%u", &sensor_id) == 1 && sensor_id >= 1 && sensor_id <= INA_SENSOR_COUNT) {
                uint8_t i = (uint8_t)(sensor_id - 1);
                float v_bus = 0.0f, v_shunt = 0.0f, current_ma = 0.0f, power_mw = 0.0f;
                if (ina_read_sensor(i, &v_bus, &v_shunt, &current_ma, &power_mw)) {
                    int v_int = (int)v_bus;
                    int v_dec = (int)((v_bus - v_int) * 100.0f);
                    if (v_dec < 0) v_dec = -v_dec;

                    respond(use_checksum, "INA[%u] (0x%02X): Bus: %d.%02dV | Shunt: %d mV | Current: %d mA | Power: %d mW",
                            sensor_id, ina_addrs[i], v_int, v_dec, (int)v_shunt, (int)current_ma, (int)power_mw);
                } else {
                    respond(use_checksum, "INA[%u] (0x%02X): Disconnected / Not detected", sensor_id, ina_addrs[i]);
                }
                return;
            } else {
                respond(use_checksum, "invalid sensor index (usage: ina <1..4>)");
                return;
            }
        }
    }

    // 6. ODrive Read Property: 'r <prop>'
    if (p[0] == 'r' && (p[1] == ' ' || p[1] == '\t')) {
        char prop[64];
        if (sscanf(p + 2, "%63s", prop) == 1) {
            if (strcmp(prop, "relay1") == 0) {
                respond(use_checksum, "%u", relay_get(1));
            } else if (strcmp(prop, "relay2") == 0) {
                respond(use_checksum, "%u", relay_get(2));
            } else if (strcmp(prop, "relay3") == 0) {
                respond(use_checksum, "%u", relay_get(3));
            } else if (strcmp(prop, "relay") == 0) {
                respond(use_checksum, "relay1=%u relay2=%u relay3=%u",
                        relay_get(1), relay_get(2), relay_get(3));
            } else if (strcmp(prop, "heartbeat") == 0) {
                respond(use_checksum, "%lu", get_heartbeat_timing());
            } else if (strcmp(prop, "auto") == 0) {
                respond(use_checksum, "%u", get_auto_mode());
            } else if (strcmp(prop, "stats") == 0) {
                respond(use_checksum, "rx=%lu tx=%lu overrun=%lu",
                        usb_stats_.rx_cnt, usb_stats_.tx_cnt, usb_stats_.tx_overrun_cnt);
            } else if (strcmp(prop, "ina") == 0) {
                for (uint8_t i = 0; i < INA_SENSOR_COUNT; i++) {
                    float v_bus = 0.0f, v_shunt = 0.0f, current_ma = 0.0f, power_mw = 0.0f;
                    if (ina_read_sensor(i, &v_bus, &v_shunt, &current_ma, &power_mw)) {
                        respond(use_checksum, "ina%u=%d.%02dV", i + 1, (int)v_bus, (int)((v_bus - (int)v_bus) * 100.0f));
                    } else {
                        respond(use_checksum, "ina%u=none", i + 1);
                    }
                }
            } else if (strncmp(prop, "ina", 3) == 0 && prop[3] >= '1' && prop[3] <= '4') {
                uint8_t i = (uint8_t)(prop[3] - '1');
                float v_bus = 0.0f, v_shunt = 0.0f, current_ma = 0.0f, power_mw = 0.0f;
                if (ina_read_sensor(i, &v_bus, &v_shunt, &current_ma, &power_mw)) {
                    respond(use_checksum, "%d.%02dV %d mA", (int)v_bus, (int)((v_bus - (int)v_bus) * 100.0f), (int)current_ma);
                } else {
                    respond(use_checksum, "disconnected");
                }
            } else if (try_respond_variable(use_checksum, prop)) {
                // Handled by variable lookup
            } else {
                respond(use_checksum, "invalid property");
            }
            return;
        } else {
            respond(use_checksum, "invalid command format");
            return;
        }
    }

    // 7. ODrive Write Property: 'w <prop> <val>'
    if (p[0] == 'w' && (p[1] == ' ' || p[1] == '\t')) {
        char prop[64];
        char val[64];
        if (sscanf(p + 2, "%63s %63s", prop, val) == 2) {
            if (strcmp(prop, "relay1") == 0) {
                relay_set(1, (uint8_t)atoi(val));
                respond(use_checksum, "relay1=%u", relay_get(1));
            } else if (strcmp(prop, "relay2") == 0) {
                relay_set(2, (uint8_t)atoi(val));
                respond(use_checksum, "relay2=%u", relay_get(2));
            } else if (strcmp(prop, "relay3") == 0) {
                relay_set(3, (uint8_t)atoi(val));
                respond(use_checksum, "relay3=%u", relay_get(3));
            } else if (strcmp(prop, "heartbeat") == 0) {
                set_heartbeat_timing((uint32_t)atoi(val));
                respond(use_checksum, "heartbeat=%lu", get_heartbeat_timing());
            } else if (strcmp(prop, "auto") == 0) {
                set_auto_mode((uint8_t)atoi(val));
                respond(use_checksum, "auto=%u", get_auto_mode());
            } else {
                respond(use_checksum, "invalid property");
            }
            return;
        } else {
            respond(use_checksum, "invalid command format");
            return;
        }
    }

    // Unknown command / not a function
    respond(use_checksum, "%s = not a function", p);
}

void ASCII_protocol_parse_stream(const uint8_t* buffer, size_t len) {
    static uint8_t parse_buffer[MAX_LINE_LENGTH];
    static bool read_active = true;
    static uint32_t parse_buffer_idx = 0;

    while (len--) {
        if (parse_buffer_idx >= MAX_LINE_LENGTH) {
            read_active = false;
            parse_buffer_idx = 0;
        }

        uint8_t c = *(buffer++);
        bool is_end_of_line = (c == '\r' || c == '\n' || c == '!');
        if (is_end_of_line) {
            if (read_active && parse_buffer_idx > 0) {
                ASCII_protocol_process_line(parse_buffer, parse_buffer_idx);
            }
            parse_buffer_idx = 0;
            read_active = true;
        } else {
            if (read_active) {
                parse_buffer[parse_buffer_idx++] = c;
            }
        }
    }
}

