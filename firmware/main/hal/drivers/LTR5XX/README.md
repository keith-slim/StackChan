# LTR5XX (LTR-553ALS-WA)

ESP-IDF port of M5Stack's MIT-licensed [M5CoreS3 LTR5XX](https://github.com/m5stack/M5CoreS3/tree/d516287642eab7baaf17a87fd330fdf4ffb01359/src/utility). See LICENSE. Only the LTR55X variant is retained.

- Uses the existing I2C master bus; no new bus or M5Unified dependency.
- Default 7-bit address 0x23, 100 kHz, 20 ms per I2C transaction.
- Device registration is lazy; checks part and manufacturer ID. Caller must keep the bus alive longer than the driver and serialize operations on the instance.
- Read/modify/write stops on failed reads; value getters return success separately from data. ALS getters are raw ADC counts (not lux). Saturation bit is meaningful only when enabled in PS_CONTR.
- Register setup, gain/rate, mode and interrupt controls derive from the official driver.
- Used by the optional Stage1 sensor monitor; disabled by default. Source is picked up by the HAL CMake glob when reconfigured. Saturation indication is enabled when monitoring starts, fresh-data status and measured gain are checked, and lux is an uncalibrated estimate. Near threshold is diagnostic only.

Example (future integration, not executed at boot):

```cpp
LTR5XX sensor(existing_bus);
Ltr5xx_Init_Basic_Para config = LTR5XX_BASE_PARA_CONFIG_DEFAULT;
if (sensor.begin(&config)) {
    sensor.setPsMode(LTR5XX_PS_ACTIVE_MODE);
    sensor.setAlsMode(LTR5XX_ALS_ACTIVE_MODE);
    // Wait for fresh measurements based on the configured rates before reading.
    uint16_t ps, ch0, ch1;
    if (sensor.getPsValue(ps) && sensor.getAlsChannels(ch0, ch1)) {
        // Use validated raw measurements.
    }
}
```
