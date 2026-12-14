# TRIAC Controller Flow

Control flow of `triac_pid_controller_v4.ino`: one pass of `loop()`, the power states, soft start, the stall guard and the interrupt chain that fires the gate.

maxPower

120 ticks, most power

minPower

550 ticks, least power

sampling window

60 ms per pass

relayOff / resume

5 / 5 + 2

serial

57600 baud

## One pass of loop()

Each pass takes about 60 ms, because `sampleAndFix()` uses the rest of the pass as its sampling window. A stalled or blocked motor skips the control block and only samples.

## Power states

The sketch boots idle with the relay open and the zero-cross interrupt detached. Soft start only runs after leaving idle. A stall latches until the setpoint pot is turned back to rest.

## Soft start

`soft` starts at minPower and drops by 5 per pass. It ends when the PID asks for less power than the ramp allows, or when the ramp has reached maxPower.

## Stall guard

Only active once soft start is over. It trips after three consecutive low, flat or falling feedback passes at a steady setpoint, then shuts the motor down in a fixed order and latches.

## Interrupts: firing and tacho

Lower OCR1A fires earlier in the half-cycle and gives more power. While `triacArmed` is 0 the compare interrupt stops the timer without touching the gate.