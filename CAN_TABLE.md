# EV Charger F1 — CAN Communication Table (ODrive v0.5.1 CANSimple Format)

## Bus & Frame Parameters
- **Bitrate:** `500 kbps` (`PCLK1 = 24 MHz`, `Prescaler = 3`, `BS1 = 13 TQ`, `BS2 = 2 TQ`, `SJW = 1 TQ`, `Sample Point = 87.5%`)
- **CAN Pins:** `PB8` (`CAN1_RX`), `PB9` (`CAN1_TX`)
- **Frame Format:** Standard 11-bit ID (`CAN_ID_STD`)
- **ID Formula (ODrive v0.5.1 CANSimple):**
  `StdId = (node_id << 5) | cmd_id`
  - `node_id`: 6-bit node ID (`0..63`, default `0`)
  - `cmd_id`: 5-bit command ID (`0x00..0x1F`)
- **Byte Order & Float Encoding:** Little-endian; all `float` variables (`vbus`, `vshunt`, `current`, `power`) are transmitted as **IEEE 754 32-bit single-precision** (`4` bytes each).
- **Read/Write Convention:**
  - Sending a **Data frame** (`RTR=0`) with the specified RX bytes executes the function / updates the state and **returns a response frame** on the same CAN ID.
  - Sending a **Remote frame (`RTR=1`)** or **0-byte Data frame** on read/state commands returns the current data/status on the same CAN ID.

---

## CAN Command Table

| Cmd ID | Full CAN ID (`node_id=0`) | Function Name | RX Bytes (Request) | TX Bytes (Return) | Payload Format (Little-Endian) |
|---|---|---|---|---|---|
| `0x00` | `0x000` | `All_Off` | 0 | 2 | `[0]` `switch_mask` (bits 0..3), `[1]` `relay_mask` (bits 0..2) |
| `0x01` | `0x001` | `Heartbeat` *(ODrive `0x001`)* | 0 / RTR | 8 | `[0]` `switch_mask`, `[1]` `relay_mask`, `[2]` `ina_mask` (bits 0..3=`ina_detected`, bit4=`status1`, bit5=`status2`), `[3]` `auto_mode`, `[4..7]` `uint32 heartbeat_ms` |
| `0x02` | `0x002` | `All_On` | 0 | 2 | `[0]` `switch_mask` (`0x0F`), `[1]` `relay_mask` (`0x07`) |
| `0x03` | `0x003` | `Switch_All_On` | 0 | 1 | `[0]` `switch_mask` (`0x0F`) |
| `0x04` | `0x004` | `Switch_All_Off` | 0 | 1 | `[0]` `switch_mask` (`0x00`) |
| `0x05` | `0x005` | `Set_Switch_1` | 1 (`0/1`) or RTR | 1 | `[0]` `switch_1_status` (`0=OFF, 1=ON`) |
| `0x06` | `0x006` | `Set_Switch_2` | 1 (`0/1`) or RTR | 1 | `[0]` `switch_2_status` (`0=OFF, 1=ON`) |
| `0x07` | `0x007` | `Set_Switch_3` | 1 (`0/1`) or RTR | 1 | `[0]` `switch_3_status` (`0=OFF, 1=ON`) |
| `0x08` | `0x008` | `Set_Switch_4` | 1 (`0/1`) or RTR | 1 | `[0]` `switch_4_status` (`0=OFF, 1=ON`) |
| `0x09` | `0x009` | `Set_Relay_1` | 1 (`0/1`) or RTR | 1 | `[0]` `relay_1_status` (`0=OFF, 1=ON`) |
| `0x0A` | `0x00A` | `Set_Relay_2` | 1 (`0/1`) or RTR | 1 | `[0]` `relay_2_status` (`0=OFF, 1=ON`) |
| `0x0B` | `0x00B` | `Set_Relay_3` | 1 (`0/1`) or RTR | 1 | `[0]` `relay_3_status` (`0=OFF, 1=ON`) |
| `0x0C` | `0x00C` | `Get_GPIO_Status` | 0 / RTR | 4 | `[0]` `switch_mask`, `[1]` `relay_mask`, `[2]` `INA219_status1`, `[3]` `INA219_status2` |
| `0x0D` | `0x00D` | `Set_All_Switches` | 1 (bitmask `[3:0]`) or RTR | 1 | `[0]` `switch_mask` (bits 0..3) |
| `0x0E` | `0x00E` | `Set_All_Relays` | 1 (bitmask `[2:0]`) or RTR | 1 | `[0]` `relay_mask` (bits 0..2) |
| `0x0F` | `0x00F` | `Get_INA_CH1_VI` | 0 / RTR | 8 | `[0..3]` `vbus1` (**IEEE 754 float**), `[4..7]` `current1` (**IEEE 754 float**) |
| `0x10` | `0x010` | `Get_INA_CH1_SP` | 0 / RTR | 8 | `[0..3]` `vshunt1` (**IEEE 754 float**), `[4..7]` `power1` (**IEEE 754 float**) |
| `0x11` | `0x011` | `Get_INA_CH2_VI` | 0 / RTR | 8 | `[0..3]` `vbus2` (**IEEE 754 float**), `[4..7]` `current2` (**IEEE 754 float**) |
| `0x12` | `0x012` | `Get_INA_CH2_SP` | 0 / RTR | 8 | `[0..3]` `vshunt2` (**IEEE 754 float**), `[4..7]` `power2` (**IEEE 754 float**) |
| `0x13` | `0x013` | `Get_INA_CH3_VI` | 0 / RTR | 8 | `[0..3]` `vbus3` (**IEEE 754 float**), `[4..7]` `current3` (**IEEE 754 float**) |
| `0x14` | `0x014` | `Get_INA_CH3_SP` | 0 / RTR | 8 | `[0..3]` `vshunt3` (**IEEE 754 float**), `[4..7]` `power3` (**IEEE 754 float**) |
| `0x15` | `0x015` | `Get_INA_CH4_VI` | 0 / RTR | 8 | `[0..3]` `vbus4` (**IEEE 754 float**), `[4..7]` `current4` (**IEEE 754 float**) |
| `0x16` | `0x016` | `Reboot` *(ODrive `0x016`)* | 0 | 1 | `[0]` `0x01` (ACK before `NVIC_SystemReset()`) |
| `0x17` | `0x017` | `Get_Vbus_Voltage` *(ODrive `0x017`)* | 0 / RTR | 8 | `[0..3]` `vbus1` (**IEEE 754 float**), `[4..7]` `vbus2` (**IEEE 754 float**) |
| `0x18` | `0x018` | `Get_INA_CH4_SP` | 0 / RTR | 8 | `[0..3]` `vshunt4` (**IEEE 754 float**), `[4..7]` `power4` (**IEEE 754 float**) |
| `0x19` | `0x019` | `Get_INA_CH5_VI` | 0 / RTR | 8 | `[0..3]` `vbus5` (**IEEE 754 float**), `[4..7]` `current5` (**IEEE 754 float**) |
| `0x1A` | `0x01A` | `Get_INA_CH5_SP` | 0 / RTR | 8 | `[0..3]` `vshunt5` (**IEEE 754 float**), `[4..7]` `power5` (**IEEE 754 float**) |
| `0x1B` | `0x01B` | `Heartbeat_Timing` | 4 (`uint32 ms`) or RTR | 4 | `[0..3]` `uint32 heartbeat_timing_ms` |
| `0x1C` | `0x01C` | `Auto_Mode` | 1 (`0/1`) or RTR | 1 | `[0]` `auto_water_control` (`0/1`) |
| `0x1D` | `0x01D` | `Get_USB_Stats` | 0 / RTR | 8 | `[0..3]` `uint32 rx_cnt`, `[4..7]` `uint32 tx_cnt` |
| `0x1E` | `0x01E` | `Save_Configuration` | 0 | 1 | `[0]` `0x00` = Saved OK, `0xFF` = Flash Error |
| `0x1F` | `0x01F` | `Erase_Configuration` | 0 | 1 | `[0]` `0x00` = Erased OK, `0xFF` = Flash Error |
