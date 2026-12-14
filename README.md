# TRIAC PID Motor Controller
Code and hardware design for a universal motor, aka a washing machine motor.
**note Neither the code nor hardware design was AI assisted. For this repository, I have used Mistral (mistral.ai) to restructure the code and make it much more presentable and Claude to generate an overview.*


# Claude-generated overview:
# TRIAC PID Motor Controller

Closed-loop speed controller for a brushed universal (AC/DC) motor with a tacho, the kind used in washing machines. It is built on an Arduino Nano (ATmega328). A zero-cross interrupt and Timer1 fire a TRIAC at a controlled phase angle, the tacho gives the speed feedback, and a PID loop (AutoPID) holds the speed at the setpoint set by a potentiometer.

## Features

- **Phase-angle control.** The zero-cross detector (pin 2) starts Timer1 and the compare interrupt fires the TRIAC gate after a programmable delay. The firing window is 120 to 550 timer ticks (16 µs per tick, about 1.9 to 8.8 ms after the zero cross). Lower value means earlier firing and more power.
- **PID speed control.** Tacho pulses are counted over a 60 ms sampling window and low-pass filtered. P, I and D gains are scaled by three potentiometers and switched between gain sets depending on the situation (near setpoint, accelerating, overshooting).
- **Soft start.** After leaving idle the firing angle is ramped from least to full power until the PID takes over.
- **Coasting.** When the motor is faster than the setpoint, TRIAC firing is disarmed for that pass instead of fighting the overshoot.
- **Stall guard.** If the feedback stays far below the setpoint for three consecutive passes, the controller shuts down in a fixed order (disarm gate, gate low, 20 ms wait, open relay) and latches until the setpoint pot is turned back to rest.
- **Power-on latch.** After power-up the motor stays off until the setpoint pot has been at rest once.
- **Power relay.** The relay opens when the setpoint drops to rest (5 or below) and closes again above 7, so noise around the threshold cannot chatter it.
- **High/low speed range.** A switch input selects between two setpoint ranges, with an indicator output for low speed.
- **Self-test.** Hold the test button while powering up to ramp the setpoint automatically between 20 and 60.
- **Serial Plotter output** at 57600 baud.

## Hardware

Arduino Nano (ATmega328, 16 MHz), a brushed universal motor with a tacho, and:

| Pin | Name | Function |
|---|---|---|
| D2 | `DETECT` | Zero-cross detect from optocoupler (external interrupt, rising edge) |
| D3 | `TACHO` | Tacho input (external interrupt, rising edge, pull-up on) |
| D4 | `LOWSPDPIN` | Low-speed indicator LED |
| D5 | `SPEEDPIN` | High/low speed range switch input |
| D6 | `POWERRELAY` | Relay that switches power to the motor |
| D8 | `SP_LOW` | LED: feedback below setpoint |
| D9 | `SP_HIT` | LED: feedback at setpoint |
| D10 | `SP_HIGH` | LED: feedback above setpoint |
| D11 | `TESTPIN` | Test-run button, active low (internal pull-up) |
| D12 | `GATE` | TRIAC gate drive |
| A0 | `PIN_SETPOINT` | Setpoint potentiometer |
| A1 | `P_GAINPIN` | P gain potentiometer |
| A2 | `I_GAINPIN` | I gain potentiometer |
| A3 | `D_GAINPIN` | D gain potentiometer |

The analog reference is set to `EXTERNAL`: a 10 k resistor from the 5 V supply to the AREF pin keeps the readings the same whether the Nano is powered from USB or not.

Schematics and PCB files go in `KiCAD_files/`.

## Software

### Requirements

- [Arduino IDE](https://www.arduino.cc/en/software) with the Arduino AVR boards package
- Library: [AutoPID](https://github.com/r-downing/AutoPID) **1.0.3** (install from the Library Manager)

### Build and upload

1. Open `triac_pid_controller/triac_pid_controller.ino`.
2. Select **Arduino Nano** (ATmega328, choose the old or new bootloader that matches your board) and the serial port.
3. Upload.

### Tuning

Motor-specific values are at the top of the sketch:

| Setting | Default | Meaning |
|---|---|---|
| `maxPower` | 120 | Earliest firing point in ticks (most power) |
| `minPower` | 550 | Latest firing point in ticks (least power). Close to the zero cross at about 610 ticks, spurious triggering starts |
| `Kp`, `Ki`, `Kd` | 1 | Base gains, multiplied by the gain pots |
| `pGainRange`, `iGainRange`, `dGainRange` | 50, 10, 5 | Full-scale value of each gain pot |
| `maxFastSetpoint`, `maxSlowSetpoint` | 190 | Setpoint at full pot travel, fast and slow range |
| `relayOff`, `resumeMargin` | 5, 2 | Setpoint at or below `relayOff` powers down; above `relayOff + resumeMargin` powers up |

The setpoint and feedback are tacho pulses per 60 ms sampling window. With 8 pulses per revolution (`TACHOPULSES`) the speed is `pulses / 8 × 60000 / window_ms` rpm.

The test-run settings (step size, dwell and step times, setpoint limits) are the `TEST_*` constants at the top of the sketch.

### Serial Plotter

Open the Serial Plotter at **57600 baud**. Each line has six values:

1. `0` (fixed reference line)
2. `110` (fixed reference line)
3. setpoint
4. feedback
5. output power, at half scale (higher means more power)
6. rpm divided by 100

While the motor is idle or stalled the line is printed once per second; while running it is printed every 50 ms.

## Operation

1. Power up with the setpoint pot at rest. The motor stays off until the pot has been read at rest once.
2. Turn the pot up. Above the restart threshold the relay closes, the zero-cross interrupt is attached and the soft start begins.
3. The PID regulates the speed to the setpoint.
4. Turning the pot back down to rest opens the relay and returns to idle.
5. If the stall guard trips, turn the pot to rest to clear the latch, then raise it again to restart.

For the full control flow (one pass of `loop()`, power states, soft start, stall guard, interrupts) see the flowchart in `Documentation/`.

## Notes

- `LOWSPDPIN` is deliberately left without a `pinMode()` call. Setting it as an output caused an audible whine on this build, so it keeps its default input state and only `digitalWrite()` toggles it.
- The firing value is clamped to the 120 to 550 window in one place (`setFiring()`), so no code path can write a value outside it into the compare register.
- The controller has been tested with different motors and loads. Each motor needs its own tuning of `minPower`, the gains and the setpoint ranges.

## License

GNU General Public License v3.0. See [`LICENSE`](LICENSE).

## Repository layout

| Folder | Contents |
|---|---|
| `triac_pid_controller/` | Arduino sketch |
| `Documentation/` | Flowcharts, notes, write-ups |
| `Research/` | Background material and references |
| `Photos/` | Build and test photos |
| `Simulation/` | Circuit and control simulations |
| `Thermo_Cam/` | Thermal camera images |
| `KiCAD_files/` | Schematics and PCB |

The empty `.gitkeep` files only keep the folders in git. Delete one once its folder has real files.
