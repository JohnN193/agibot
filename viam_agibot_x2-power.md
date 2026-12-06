# Model viam:agibot:x2-power

Viam `power_sensor` for the X2's battery, from the AimDK PMU state topic
`/aima/hal/pmu/state` (`PmuState`, 1 Hz).

| Method        | Source |
|---------------|--------|
| `get_voltage` | Battery pack voltage (V) from the BMS, or the PMU's battery voltage when the BMS reports none |
| `get_current` | Current drawn from the battery (A). The BMS reports charging as positive; this flips it so discharge is positive, like the G2 |
| `get_power`   | Voltage times current (W) |
| `GetBatteryPercent` | BMS remaining capacity (%) and whether the BMS charge flag is set. Shown on the app's power sensor card. |

The BMS fields keep their last value when the PMU loses contact with the BMS, so they can be stale.

## Readings

`get_readings` also reports:

| Reading                  | Meaning |
|--------------------------|---------|
| `battery_percent`        | Remaining capacity (%) |
| `charging`               | The BMS charge flag is set |
| `battery_remaining_mah`  | Remaining capacity (mAh) |
| `battery_cycle_count`    | Charge cycles |
| `battery_temperature_c`  | Pack temperature |
| `battery_output_power_w` | Pack output power as the BMS reports it |
| `battery_faults`         | BMS fault flags that are set (over/under voltage, over current, temperature, MOSFET...) |
| `bus_48v_volts`, `bus_48v_amps` | The 48 V bus |
| `pmu_temperature_c`      | Power management unit temperature |
| `fan_rpm`                | PMU fan speed |
| `pmu_faults`             | 48 V bus over-current or over-temperature |

## Configuration

```json
{}
```

## DoCommand

| Command | Description |
|---------|-------------|
| `raw`   | The full `PmuState` message, with the BMS and PMU status bits decoded into `bms_flags` and `pmu_flags`. |
