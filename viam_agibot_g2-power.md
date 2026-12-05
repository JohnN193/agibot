# Models viam:agibot:g2-power and viam:agibot:g2-battery

`g2-battery` is a plain `sensor` with the same readings as `g2-power` below. Use it to see
battery percent and charging status in the app: the app's power sensor card only shows
voltage, current and power.

## viam:agibot:g2-power

Viam `power_sensor` for the G2's batteries and charger, from the GDK's
`Robot.get_chassis_power_state` (the robot has two batteries).

| Method        | Source |
|---------------|--------|
| `get_voltage` | Battery output voltage (V), highest of the batteries |
| `get_current` | Battery output current (A), summed over the batteries |
| `get_power`   | Battery output power (W), summed over the batteries |

While the charger is plugged in the robot runs from it, so battery output current and power can read 0.

## Readings

`get_readings` also reports:

| Reading                  | Meaning |
|--------------------------|---------|
| `battery_percent`        | State of charge, averaged over the batteries |
| `charging`               | Any battery reports it is charging |
| `charger_plugged_in`     | The charge plug is inserted |
| `charging_amps`          | Charging current into the batteries |
| `charger_input_volts`, `charger_input_amps`, `charger_input_watts` | Power coming in from the charger |
| `battery_health_percent` | Lowest state of health of the batteries |
| `battery_temperature_c`  | Highest battery temperature |
| `power_board_temperature_c` | Chassis power board temperature |
| `emergency_stop_pedal_state` | The chassis emergency stop pedal |
| `battery_0`, `battery_1` | Every field the GDK reports for each battery |

## Configuration

```json
{}
```

## DoCommand

| Command | Description |
|---------|-------------|
| `raw`   | The GDK's full chassis and chest power state. |
