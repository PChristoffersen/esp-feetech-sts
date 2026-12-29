# esp-feetech-sts

ESP-IDF component for Feetech STS series serial bus servos (STS3215, STS3032, ...).

- Raw protocol: PING, READ, WRITE, REG WRITE, ACTION, SYNC READ, SYNC WRITE
- Split-phase SYNC READ for control loops: send the request, do other work, collect the replies later
- Register map plus encode/decode helpers (little-endian, sign-magnitude)
- Helpers for motion (position, speed, PWM, also as SYNC WRITE), EEPROM configuration, ID and baud changes, scanning
- Passive stream decoder and reply matcher for snooping or forwarding bus traffic
- Thread-safe through a per-bus mutex; no internal tasks; no allocation after the bus is created
- C API, usable from C++

Requires ESP-IDF 6.0 or later.

## Hardware

The servos share one half-duplex data line. Connect the ESP32's UART TX and RX to a half-duplex adapter that
drives that line, for example the Waveshare "Servo Driver with ESP32" board or a 74HC126-style tri-state
buffer circuit. The adapter must switch direction itself; the driver does not toggle a direction pin.

If the adapter echoes transmitted bytes back on RX, set `tx_echo = true` in the bus configuration. The
`ping_scan` example checks for echo.

## Installation

Add the component to your project's `main/idf_component.yml`:

```yaml
dependencies:
  pchristoffersen/esp-feetech-sts:
    git: https://github.com/PChristoffersen/esp-feetech-sts.git
```

Set `CONFIG_FREERTOS_HZ=1000` for control loops. UART reads wait in FreeRTOS ticks, so at the default 100 Hz
a timeout can take up to 10 ms.

## Quick start

```c
#include "feetech_sts.h"

fsts_bus_config_t config = FSTS_BUS_DEFAULT_CONFIG(UART_NUM_1, GPIO_NUM_19, GPIO_NUM_18);
fsts_bus_handle_t bus;
ESP_ERROR_CHECK(fsts_bus_new(&config, &bus));

// Move servo 1 to the centre at 1500 steps/s with acceleration 50
fsts_set_torque(bus, 1, true);
fsts_set_goal_position(bus, 1, 2048, 1500, 50);

// Read the RAM registers and decode what you need
uint8_t ram[FSTS_RAM_SIZE];
if (fsts_read(bus, 1, FSTS_RAM_START, ram, sizeof(ram), NULL) == ESP_OK) {
    int16_t position = fsts_reg_present_position(ram, FSTS_RAM_START);
    int16_t speed = fsts_reg_present_speed(ram, FSTS_RAM_START);
    float volts = fsts_voltage_to_volts(fsts_reg_u8(ram, FSTS_RAM_START, FSTS_REG_PRESENT_VOLTAGE));
}
```

## API overview

| Header | Contents |
|---|---|
| `feetech_sts.h` | Includes everything below |
| `feetech_sts_bus.h` | Bus handle, configuration, statistics, raw instructions, split-phase SYNC READ |
| `feetech_sts_regs.h` | Register addresses, enums, status bits, sign bits, encode/decode helpers, unit conversions |
| `feetech_sts_servo.h` | Torque, goal position/speed/PWM (single and SYNC WRITE), mode, EEPROM configuration, scan |
| `feetech_sts_decoder.h` | Passive stream decoder and reply matcher for observed traffic |

All functions return `esp_err_t`. Reply errors map to `ESP_ERR_TIMEOUT` (no reply), `ESP_ERR_INVALID_CRC` and
`ESP_ERR_INVALID_RESPONSE` (wrong ID, length or echo). The servo's status byte (voltage, temperature, overload
and so on) does not fail a call; pass a `status` pointer to receive it.

### Reading and decoding registers

Read any block with `fsts_read()` (one servo) or `fsts_sync_read()` (several servos, split into several
requests if needed), then decode it with the `fsts_reg_*()` helpers. They take the buffer and the address the
block was read from, and use absolute register addresses:

```c
uint8_t regs[2 * 15];                                   // present position (56) .. present current (70)
esp_err_t results[2];
fsts_sync_read(bus, FSTS_REG_PRESENT_POSITION, 15, ids, 2, regs, results, NULL);
int16_t load = fsts_reg_present_load(&regs[15], FSTS_REG_PRESENT_POSITION);   // second servo
```

### Control loops

A split-phase SYNC READ lets the servos reply while the application does other work. `fsts_sync_read_start()`
sends the request and returns while still holding the bus. From the same task, `fsts_sync_read_next()` takes
one servo's result at a time as the replies arrive, with the servo's index in the ID array; missing servos are
reported individually after the shared deadline, and `ESP_ERR_NOT_FOUND` means all results were taken.
`fsts_sync_read_finish()` collects any remaining results and releases the bus; `fsts_sync_read_abort()` drops
them instead. Until then, other calls from that task return `ESP_ERR_INVALID_STATE`, and other tasks wait for
the bus.

```c
uint8_t regs[15];
for (size_t i = 0; i < 2; i++) {
    size_t index;
    esp_err_t err = fsts_sync_read_next(bus, &txn, &index, regs, NULL);
    if (index == SIZE_MAX) {
        fsts_sync_read_abort(bus, &txn);  // UART error
        return err;
    }
    if (err == ESP_OK) {
        /* process regs for ids[index] */
    } else {
        /* handle the reply error for ids[index] */
    }
}
fsts_sync_read_finish(bus, &txn, NULL, NULL, NULL);    // releases the bus
/* run the controller */
fsts_sync_goal_pwm(bus, ids, 2, pwm);                   // both servos in one frame
fsts_sync_read_start(bus, FSTS_REG_PRESENT_POSITION, 15, ids, 2, &txn);
```

On the bench, two STS3215 servos at 1 Mbps ran this loop at 1 kHz in PWM mode, and at 500 Hz in position mode.
See the `sync_control` example.

### EEPROM settings

Setters for EEPROM registers (mode, angle limits, offset, PID, ...) take effect immediately but are lost at
power-off unless the EEPROM is unlocked while writing. While unlocked, the servo commits each write to flash
before acknowledging it, which takes up to about 40 ms; writes to EEPROM addresses therefore wait up to
`eeprom_write_timeout_us` (default 100 ms) for the acknowledgement. Use `fsts_eeprom_write_persistent()`, or wrap the
setters in `fsts_eeprom_unlock()` / `fsts_eeprom_lock()` under `fsts_bus_lock()`. `fsts_set_id()` and
`fsts_set_baud()` always persist the change and confirm it by pinging the servo at the new ID or baud rate.

### Direct UART access

While holding `fsts_bus_lock()`, an application may use the UART directly (`fsts_bus_get_uart_port()`), for
example to forward traffic from a PC. Use `fsts_bus_add_raw_bytes()` to include that traffic in the bus
statistics.

## Examples

| Example | Shows |
|---|---|
| `ping_scan` | TX echo check, broadcast ping, scanning all IDs |
| `position_control` | Moving one servo and decoding its RAM registers; staged move with REG WRITE + ACTION |
| `sync_control` | Balancer-style 2-servo loop: split-phase SYNC READ + SYNC WRITE (PWM and position), with timing |
| `configure_servo` | Decoding the EEPROM, persistent writes, changing and restoring ID and baud rate |

Each example has a menuconfig section for the UART pins. The defaults match the Waveshare board: UART1, TX
GPIO19, RX GPIO18.

## Bus monitor

`tools/bus_monitor.py` decodes traffic seen by a second, receive-only serial adapter on the servo bus
(requires pyserial):

```sh
python3 tools/bus_monitor.py -p /dev/ttyACM0 --raw capture.txt   # live, also saved
python3 tools/bus_monitor.py --replay capture.txt               # decode a saved capture
```

## License

BSD-3-Clause, see [LICENSE](LICENSE).
