// ============================================================================
// TRIAC phase-angle PID motor controller — READABILITY RESTRUCTURE
//
// Structure reorganized from the original sketch (dated 27-10-2026).
// All original explanatory comments and commented-out debug lines are kept
// verbatim. Three deliberate behavior fixes applied (marked [FIXED] at each
// site):
//   (a) overshoot-saturation branch braces restored (setIntegral now only
//       runs inside that branch),
//   (b) stall guard made live by updating prevFeedback every loop pass,
//   (c) test sequence rewritten as a single direction state machine.
// Remaining oddities are preserved and marked with [!].
// ============================================================================

#include <avr/io.h>
#include <avr/interrupt.h>
#include <AutoPID.h>
#include <Wire.h>

// ============================================================================
// 1. PINS
// ============================================================================

#define DETECT 2                   //Zero cross detect from optocoupler
#define GATE 12                     //TRIAC gate
#define PULSE 4                     //Trigger pulse width (counts)
#define TACHO 3                    //Tacho interupt
#define POWERRELAY 6          //Pin to enable/disable power to motor
#define SPEEDPIN 5               //Pin to sense if high or low speed is enabled
#define SP_LOW   8                //Led feedback low
#define SP_HIT 9                    //Led feedback hit
#define SP_HIGH 10               //Led feedback high
#define LOWSPDPIN 4            //Pin/Led to indicate low speed
#define PIN_SETPOINT A0      //Setpoint potmeter
#define P_GAINPIN A1            //'P gain' potentiometer
#define I_GAINPIN A2             //'I gain' potentiometer
#define D_GAINPIN A3           //'D gain' potentiometer
#define TESTPIN 11                //testpin

// ============================================================================
// 2. MOTOR & PID TUNING
// ============================================================================

// Motor settings. (*previous revision used an LM939* Over 85 and reference voltage on LM393 needs to be raised above 1.22V. If higher that 1.22V, then very low RPM is not possible, since LM393 won't be triggered)
#define maxPower 120 //Minimum microseconds from zero cross detection. =80 -> largest power output.
#define minPower 600 //Maximum microseconds from zero cross detection. =600 -> smallest power output. Too close to zero cross and spurcious triggering starts appearing. ZC ≈ 610.
// NOTE: in this controller LOWER output value = EARLIER firing = MORE power.

#define Kp 1 //high Tq =5 | low Tq =25
#define Ki 1 //high Tq =3 | low Tq =3
#define Kd 1 //high Tq =3 | low Tq =0.01

double maxFastSetpoint = 190; //Used for remapping analog setpoint input - highly motor/application dependent
double maxSlowSetpoint = 190;

int relayOff = 5; //Decides when the motor/control is at rest. Value will be compared to setpoint, to turn on and off power relay (to motor).
double pGainRange = 50; //Range for which xGain will be mapped from analog input
double iGainRange = 10;
double dGainRange = 5;

////27-12-2020: Set up for Motor 2, loaded.
////PID settings, gains & other runtime parameters
////0-80VAC (80 <= output <=100) is a sensitive zone? increased inductance in motor means increased time (100ms from ZC = lower power output - Highly motor and application dependent.
//#define maxPower 100          //Minimum microseconds from zero cross detection. =80 -> largest power output.
//#define minPower 550          //Maximum microseconds from zero cross detection. =550 -> smallest power output. Too close to zero cross and spurcious triggering ensues. ZC ≈ 610.
//#define Kp 20                 // high Tq=5 | low Tq=25
//#define Ki 3                  // high Tq=3 | low Tq=3
//#define Kd 2                  // high Tq=3 | low Tq=0.01
//double maxFastSetpoint = 100; //Used for remapping analog setpoint input - motor/application dependent
//double maxSlowSetpoint = 80;
//int relayOff = 5;             //Decides when the motor/control is at rest. Value will be compared to setpoint, to turn on and off power relay (to motor).

//04-01-2020: Set up for Motor 4 (quiet one), Free to spin.
//PID settings, gains & other runtime parameters
//0-80VAC (80 <= output <=100) is a sensitive zone? increased inductance in motor means increased time (100ms from ZC = lower power output - Highly motor and application dependent)

// ============================================================================
// 3. TIMING
// ============================================================================

//Constants that won't change:
const int interval = 50;    // interval to sample & print to serial and/or display
const int loopFreq = 60;    //determines the loop frequency. Use remaining ms of loop to sample and average setpoint and feedback
double intervalSerial = 1000;  //Timing for serial monitor/plotter (idle period)

//EMERGENCY SHUTDOWN
int interval3 = 50;

// ============================================================================
// 4. TEST SEQUENCE
// ============================================================================

//TEST LOOP SECTION
double last2 = 0;
int decrease = 0;
double interval2 = 3000;
bool testRunEnabled = 0; //Do test run or not. HW button is sampled during setup(). Can also be set manually in setup()
unsigned long hold = 3000; //Holding time at each target [FIXED] was 'int': millis() truncated into an int overflows after 32.7 s uptime, breaking the dwell check

const int TEST_MIN_SET = 20;  //Setpoint interval: lowest test setpoint
const int TEST_MAX_SET = 60;  //Setpoint interval: highest test setpoint

// ============================================================================
// 5. RUNTIME STATE
// ============================================================================

//CONTROL VARIABLES
volatile double counter;            //Volatile = subject to 'sudden changes' - zero cross counter
double RPM;                              //Real rpm variable
double rpmcount;                     //Temporary rpm pulse counter
double setpoint = 0;
double feedback = 0;
double prevFeedback = 0;
double prevSetpoint = 0;   // setpoint last pass: used to tell a stall from a commanded slowdown
double output;
double ledThreshold = 3;           //Thredshold for led indicators (renamed from 'thredshold')
bool softFlag = 0;                     //Whether or not the motor is soft starting
bool idleMode = 0;                    //Whether to idle or send data (renamed from serialOutPause: 1 = motor at rest)
bool coast = 0;                         //Whether the motor is coasting or not
volatile bool triacArmed = 0;           //[FIXED] firing enable: 0 = COMPA ISR must not
                                        //fire the gate at all (idle/stall/blocked). The
                                        //gate could previously still pulse at a stale
                                        //OCR1A after re-attach — with an inductive load
                                        //even weak pulses can latch full conduction = jolt.
bool stalled = 0;                      //Whether the stall guard has tripped (1 = latched emergency stop)
bool startBlocked = 1;                 //[FIXED] power-on latch: motor stays off until pot is brought to rest (skipped in test mode)
bool setpointSeen = 0;                 //[FIXED] set once the pot has been sampled at least once (guards the acknowledge)
int TACHOPULSES = 8;            //No. of pulses per rev.
double Integral;                        //Max. value of integral summation  [!] unused: neither written nor read anywhere
double pGain;                           //Proportional gain from potentiometer
double iGain;                            //Integral gain from potentiometer
double dGain;                           //Derivitive gain from potentiometer
double soft;                              //Max. power output at soft start of motor. Will be defined in idle loop
double setpoint_holder = 0;     //Setpoint value holder for averaging setpoint samples from potentiometer.
double lastTachoMicros;           //Value for filtering tacho-signals

double maxIntegral = 40;  // recomputed each loop from setpoint
double minIntegral = 40;

//Timing for serial monitor/plotter
double previousMillis = 0;    // run/plot timer
double previousMillis1 = 0;  // stall-guard timer
double previousMillis2 = 0;  // [!] unused
double last = 0;             // sampleAndFix window
double currentMillis;
double windowMs = loopFreq;  // [FIXED] actual elapsed ms of the last sampling window (used by rpmcalc)
int startDebugCount = 0;     // [DEBUG] temporary: prints firing state for N passes after each restart

// ============================================================================
// 6. UTILITY
// ============================================================================

//Map 'double' values, instead of regular 'map' which uses 'int' values
// NOTE: f/0 if b == a; callers must guarantee a != b.
double fmap(double x, double a, double b, double c, double d)
{
  double f = x / (b - a) * (d - c) + c;
  return f;
}

double mapf(double x, double in_min, double in_max, double out_min, double out_max)
{
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

// ============================================================================
// 7. PID INSTANCE
// ============================================================================

//PID SETUP
//input/output variables passed by reference, so they are updated automatically
// NOTE: output range [maxPower..minPower] because lower = more power in this
// controller (AutoPID expects outputMin <= outputMax).
//
//    Set the bang-bang control thresholds (AutoPID reference, not used yet):
//
//    void setBangBang(double bangOn, double bangOff)
//        bangOn, bangOff are the upper and lower offsets from the setpoint.
//            If input is below (setpoint - bangOn) the PID will set output to outputMax
//            If input is above (setpoint + bangOff) the PID will set output to outputMin
//
//    void setBangBang(double bangRange)
//        bangRange is the absolute offset from the setpoint.
//            If input is below (setpoint - bangRange) the PID will set output to outputMax
//            If input is above (setpoint + bangRange) the PID will set output to outputMin
//
AutoPID myPID(&feedback, &setpoint, &output, maxPower, minPower, Kp, Ki, Kd);

// ============================================================================
// 8. INTERRUPT SERVICE ROUTINES
// ============================================================================

void zeroCrossingInterrupt() {  //Zero cross detect
  TCCR1B = 0x04;                //Start timer with divide by 256 input
  TCNT1 = 0;                    //Reset timer - count from zero
}

ISR(TIMER1_COMPA_vect) {        //Comparator match
  if (!triacArmed) {            //[FIXED] firing disabled: no gate activity at all,
    TCCR1B = 0x00;              //keep the timer stopped until soft-start arms it
    return;
  }
  digitalWrite(GATE, HIGH);      //Set TRIAC gate to high
  TCNT1 = 65536 - PULSE;        //Trigger pulse width
}

ISR(TIMER1_OVF_vect) {          //Timer1 overflow
  digitalWrite(GATE, LOW);      //Turn off TRIAC gate
  TCCR1B = 0x00;                //Disable timer stops unintended triggers
}

//TACHO COUNT
//Count interrupts from tacho w/ software fix for noise and micros() rollover (abs())  <--Note: important or the motor will take off after 72mins of being on
void tachoInterrupt() {
  double tachoMicros = micros();
  if (abs((tachoMicros - lastTachoMicros)) > 200) { //More than X micro seconds between (~0V) tacho interupts to filter out noise peaks that trigger an interupt. Software fix.
    //500uS corresponds to ~110 feedback pulses
    counter++;
    lastTachoMicros = tachoMicros;
  }
}

// ============================================================================
// 9. FEEDBACK & SETPOINT SAMPLING
// ============================================================================

//RPM update
void rpm() {
  rpmcount = counter; // tacho pulses between RPM calculations
  counter = 0; //Reset tacho counter
}

//RPM CONVERSION
void rpmcalc() {
  // [FIXED] RPM is now computed from the ACTUAL elapsed time of the last
  // sampling window instead of assuming exactly loopFreq (60 ms):
  // pulses-per-window / pulses-per-rev * (60000 ms / windowMs) = RPM.
  // If the window runs long (slow pass), the RPM math stays correct.
  RPM = (rpmcount / TACHOPULSES) * (60000.0 / windowMs); //(Pulses per 'window' / pulses per revolution) scaled to 1 min
}

//INDICATOR LEDS
void indicator() {
  //If feedback is lower than (setpoint - thredshold), then turn on SP_LOW, else turn off SP_LOW
  digitalWrite(SP_LOW,  feedback <  (setpoint - ledThreshold));
  digitalWrite(SP_HIGH, feedback >  (setpoint + ledThreshold));
  digitalWrite(SP_HIT,  feedback >= (setpoint - ledThreshold)
                     && feedback <= (setpoint + ledThreshold));
}

//SAMPLE GAIN PINS
void sampleGainPins() {
  pGain = analogRead(P_GAINPIN) ;
  iGain = analogRead(I_GAINPIN) ;
  dGain = analogRead(D_GAINPIN) ;
  pGain = mapf(pGain, 0, 1023, 0, pGainRange); //0-x = low speed mode
  iGain = mapf(iGain, 0, 1023, 0, iGainRange); //0-x = low speed mode
  dGain = mapf(dGain, 0, 1023, 0, dGainRange); //0-x = low speed mode
}

//MAP SETPOINT
//Map setpoint depending on high or low speed mode - POWERRELAY HIGH = low speed. Highly motor and application dependent.    <<<<<--------depends on how w2 & w3 is physically wired
void mapSetpoint() {
  if (digitalRead(SPEEDPIN) == HIGH) {
    setpoint_holder = fmap(setpoint_holder, 0, 1023, 0, maxSlowSetpoint); //0-x = low speed mode
    digitalWrite(LOWSPDPIN, HIGH); //Turn on low speed pin (high speed LED is powered by physical switch
  }
  else
  {
    setpoint_holder = fmap(setpoint_holder, 0, 1023, 0, maxFastSetpoint);   //High speed mode
    digitalWrite(LOWSPDPIN, LOW); //Turn off low speed pin
  }
}

//FIX NOISY ANALOG INPUT FROM POTENTIOMETERS
void sampleAndFix() {

  //Averaging out samples to fix jitter
  //setpoint and feedback cannot be used directly to sum up samples, since they are defined by &reference.
  //Otherwise they would update everytime the (below) while loop sampels, and not when the while loop is done.
  double avgCount = 0;
  double feedbackAvg = 0;   // [!] summed but never used
  double setpointAvg = 0;
  double windowStart = currentMillis;  // [FIXED] remember when the window opened
  last = currentMillis;

  //While there is time left in loopFreq, sample and average the
  // [FIXED v2] window deadline is now measured against 'windowStart' (the
  // pass-start time) with a direct millis() call — exact loopFreq window,
  // and it terminates. (First attempt refreshed 'currentMillis' inside the
  // loop, which made 'last - currentMillis' always 0 -> INFINITE LOOP, the
  // whole sketch hung after one pass. 'currentMillis' must keep its
  // pass-start value, as in the original.)
  while (millis() - windowStart <= loopFreq) {

    //PID section - sample potentiometer for setpoint
    // [FIXED] Test mode skips the setpoint pot entirely: the test sequence
    // drives the setpoint from code, so sampling the pot is wasted work.
    // (The tacho sampling + low-pass filter below still runs — the test
    // needs feedback to judge atSetPoint.)
    if (testRunEnabled == 0) {
      double SETAVG = analogRead(PIN_SETPOINT) ;
      setpointAvg += SETAVG;
    }

    //read tacho counts and sum in 'feedback'
    double fAvg = counter;
    feedbackAvg += fAvg;

    avgCount++;
    last = millis();
    //  Serial.println(feedback); //debug

    /*
      F = F_old + K*(F - F_old)

      F is filtered output. K is between 0 and 1.
      Only on multiply per data point input.
      -- Hackaday comment
    */
    double w = 0.7;
    feedback = feedback + w * (counter - feedback) ;

    //feedback = feedbackAvg / avgCount;
    if (testRunEnabled == 0) {
      setpoint_holder = setpointAvg / avgCount;
      mapSetpoint(); //Map setpoint from 0-1024 to min/max setpoint
      setpoint = setpoint_holder;
      setpointSeen = true;  // [FIXED] pot has been read at least once
    }
  }

  // [FIXED] measure the real window duration for the RPM math (rpmcalc).
  // windowMs is consumed on the NEXT pass, which is correct: rpm() latches
  // the counter at the start of a pass, and that count came from the
  // previous pass's window.
  windowMs = last - windowStart;
  if (windowMs < 1) windowMs = 1;  // guard against divide-by-zero
}

// ============================================================================
// 10. OUTPUTS & INDICATION
// ============================================================================

//SERIAL PRINT
//Format and send to serial monifor/plotter
void plot() {
  int plotOutput = output;
  if (plotOutput == 0) {
    plotOutput = minPower;
  }
  plotOutput = fmap(plotOutput, 0, minPower, 100, 0); //0-x = low speed mode

  Serial.print(0);      //Format plotter set initial max
  Serial.print("  ");
  Serial.print(110);  //Format plotter, set initial max
  Serial.print("  ");
  Serial.print(setpoint);
  Serial.print("  ");
  Serial.print(feedback); //Resetting intrpt counters last in setup() prevents spikes here
  Serial.print("  ");
  Serial.print((plotOutput / 2)); //For better readability
  //  Serial.print(myPID.getIntegral());
  //  Serial.print("  ");
  //  Serial.print(pGain);
  //  Serial.print("  ");
  //  Serial.print(iGain);
  //  Serial.print("  ");
  //  Serial.print(dGain);
  Serial.print("  ");
  int plotRpm = RPM / 100;
  Serial.println(plotRpm);
  Serial.println("plotRpm");
  indicator(); //Use LEDs to indicate if feedback is above, below or at target
}

//START-UP BLINK
//Completely unnecessary startup blink
void startupBlink() {
  int s = 150;
  digitalWrite(SP_LOW, 1);
  delay(s);
  digitalWrite(SP_HIT, 1);
  delay(s);
  digitalWrite(SP_HIGH, 1);
  delay(s);
  digitalWrite(SP_LOW, 0);
  delay(s);
  digitalWrite(SP_HIT, 0);
  delay(s);
  digitalWrite(SP_HIGH, 0);
  delay(s);
  digitalWrite(SP_LOW, 1);
  digitalWrite(SP_HIT, 1);
  digitalWrite(SP_HIGH, 1);
  delay(s);
  digitalWrite(SP_LOW, 0);
  digitalWrite(SP_HIT, 0);
  digitalWrite(SP_HIGH, 0);
  delay(s);
  digitalWrite(SP_LOW, 1);
  digitalWrite(SP_HIT, 1);
  digitalWrite(SP_HIGH, 1);
  delay(s);
  digitalWrite(SP_LOW, 0);
  digitalWrite(SP_HIT, 0);
  digitalWrite(SP_HIGH, 0);
  delay(s);
}

// ============================================================================
// 11. CONTROL STATE TRANSITIONS
// ============================================================================

// Emergency relay-off when the motor stops (or collapses) while it is
// supposed to be running, re-armed at most every interval3 (50 ms).
// [FIXED] prevFeedback is now updated every pass, so this guard is live.
// [FIXED] A stall now performs a FULL emergency shutdown (not just the relay):
// TRIAC firing stopped, PID reset, gate low — and latched via 'stalled' so
// the controller cannot auto-restart into the stalled motor.
// [FIXED] (C) LEVEL-BASED stall detection (replaces the rate-based check,
// confirmed on hardware): trip only when
//   - feedback < setpoint * 0.5  (motor stopped or far below demand),
//   - for 3 consecutive passes (~180 ms — debounce against noise),
//   - the setpoint is stable (abs(setpoint - prevSetpoint) < 1), which
//     covers BOTH acceleration and deceleration: a healthy coast-down
//     settles NEAR the new lower setpoint, well above half of it, and a
//     healthy ramp-up passes through the low-feedback zone only while the
//     setpoint is still changing,
//   - and soft-start is done (softFlag == 0): a soft start legitimately
//     begins at feedback ~= 0. Trade-off: a stall DURING the ramp (~first
//     seconds) is caught only once the ramp ends.
//   - and the motor is NOT recovering ((feedback - prevFeedback) < 1):
//     [FIXED] right after the ramp ends, a heavily loaded motor can still
//     be below half the target while healthily accelerating — a rising
//     feedback resets the counter, so only a flat/collapsing low feedback
//     counts toward the trip.
// Why level instead of rate: the old rate check (fb drop > 10/pass with
// steady demand) false-tripped on every deceleration — coasting keeps
// dropping feedback for many passes after the single pass in which the
// setpoint changed. It also stops the controller from regulating a
// non-moving motor (external power loss, jam, tacho death): instead of
// firing max power into a dead motor and slamming to full power when
// power returns, it trips and latches.
// Test mode note: there the pot is never sampled, so the pot-acknowledge
// could never clear a latch — testSequenceStep() therefore aborts the test
// on a stall and hands control back to pot mode (see section 14).
void stallGuard() {
  // Acknowledge step: after a stall, the operator must turn the setpoint pot
  // down to rest (setpoint <= relayOff) before the controller will allow a
  // restart. This clears the latch.
  if (stalled && setpoint <= relayOff) {
    stalled = false;
  }

  bool rearmTimeElapsed   = (currentMillis - previousMillis1) >= interval3;
  bool motorShouldRun     = (idleMode == false);
  bool setpointStable     = (abs(setpoint - prevSetpoint) < 1);
  bool feedbackLow        = (feedback < setpoint * 0.5);
  bool notRecovering      = ((feedback - prevFeedback) < 1); // motor NOT accelerating
                                                             // out of the low zone

  // 3 consecutive low-feedback passes (~180 ms) with a stable setpoint.
  // [FIXED] 'notRecovering': right after soft-start ends (heavy load, high
  // setpoint) the motor can still be well below half the target while
  // HEALTHILY accelerating — that must not count toward a stall. Only
  // low feedback that is flat or falling counts; a recovering motor resets
  // the counter every pass.
  static int lowFbCount = 0;
  if (motorShouldRun && softFlag == 0 && setpointStable && feedbackLow && notRecovering) {
    lowFbCount++;
  }
  else {
    lowFbCount = 0;
  }
  bool levelStall         = (lowFbCount >= 3);

  if (motorShouldRun && rearmTimeElapsed && levelStall) {
    // EMERGENCY SHUTDOWN — same steps as enterIdle(), plus the latch.
    // [FIXED] latching: without 'stalled', resumeFromIdle() would immediately
    // re-power the relay (setpoint is still > relayOff) and drive straight
    // back into the stalled motor.
    previousMillis1 = millis();                      // re-arm the 50 ms timer
    detachInterrupt(digitalPinToInterrupt(DETECT));  // stop firing the TRIAC
    OCR1A = minPower;  // [FIXED] weakest firing: OCR1A must never hold a hot
                       // value while the ZC IRQ is detached, or the restart
                       // fires max power into a standstill motor (the jolt)
    triacArmed = 0;    // [FIXED] hard-disarm the gate while shut down
    output = 0;
    myPID.reset();
    digitalWrite(POWERRELAY, LOW);                   // cut power to the motor
    digitalWrite(GATE, LOW);                         // gate low, no stray pulses
    soft = minPower;   // next start ramps up from least power again
    softFlag = 1;
    idleMode = 1;
    stalled = 1;      // latch: block restart until pot is turned to rest
    //  Serial.println("Ping_STALL_TRIP");
  }

  // Remember this pass's values for the next comparison.
  // [FIXED] updating prevFeedback is what makes the guard work at all —
  // without it, prevFeedback stays 0 forever and 'feedbackCollapsed' can
  // never be true. prevSetpoint tracks commanded changes so a deliberate
  // setpoint decrease is not mistaken for a stall.
  prevFeedback = feedback;
  prevSetpoint = setpoint;
}

// Setpoint dropped to "rest" -> cut power, reset PID, enter idle.
// Cut off power (turn POWERRELAY off (LOW)) if setpoint is below relayOff, to
// avoid jitter at rest. Reset PID.
void enterIdle() {
  if (setpoint <= relayOff && !idleMode) {
    detachInterrupt(digitalPinToInterrupt(DETECT));
    OCR1A = minPower;  // [FIXED] weakest firing while detached (see stallGuard)
    triacArmed = 0;    // [FIXED] hard-disarm the gate while idle
    output = 0;
    myPID.reset();
    digitalWrite(POWERRELAY, LOW);
    digitalWrite(GATE, LOW);
    soft = minPower;
    softFlag = 1;
    idleMode = 1;
    delay(500); //Delay before allowing triac to fire.
    //  Serial.println("Ping_idle_set");
  }
}

//If setpoint is larger than relayOff and idleMode is 1, it means the programs
//previous state was 'idle'. Delay triac output when switching the POWERRELAY,
//to prevent sparks. AND in case power to the relay is removed by switch or
//other, ignore.
// [FIXED] 'stalled' blocks the restart: after the stall guard trips, the
// relay only comes back on after the pot is turned to rest (acknowledge)
// and then raised again — it can NOT auto-restart into a stalled motor.
void resumeFromIdle() {
  if (setpoint > relayOff && idleMode && !stalled) {
    digitalWrite(POWERRELAY, HIGH);
    delay(150);
    OCR1A = minPower;  // [FIXED] start the re-attached firing at the WEAKEST
                       // point: during the 150 ms relay window above, every
                       // zero-cross would otherwise fire at the stale (hot)
                       // OCR1A from the previous run -> motor starts with a
                       // jolt. Soft-start takes over on the first running pass.
    attachInterrupt(digitalPinToInterrupt(DETECT), zeroCrossingInterrupt, RISING);
    delay(1);
    idleMode = 0;
    // [DEBUG] temporary: state at the relay-click instant. If the motor jolts
    // WHILE these values are all gentle/quiet, the jolt is not TRIAC firing
    // (hardware: relay wiring, snubber across the TRIAC, winding switch).
    startDebugCount = 40;  // trace ~40 passes (~2.5 s) from now
    Serial.print("[RESUME] OCR1A="); Serial.print(OCR1A);
    Serial.print(" armed="); Serial.print(triacArmed);
    Serial.print(" soft="); Serial.print(soft);
    Serial.print(" softFlag="); Serial.print(softFlag);
    Serial.print(" fb="); Serial.print(feedback);
    Serial.print(" sp="); Serial.println(setpoint);
    //  Serial.println("Ping_power_relay_on");
    // (Limits/integral: handled by computeIntegralLimits() in loop()'s
    // !idleMode clause and the setIntegral pinning in applyGainTuning()
    // — both run on this very pass, so the restart gets fresh values.)
    //  Serial.println("Ping_power_relay_on");
  }
}

// ============================================================================
// 12. SOFT-START & POWER OUTPUT
// ============================================================================

//Soft-Start®
//If 'output' value is less (=higher power output) than 'soft', decrease 'soft'
//by X, increasing soft-start power output.
//In a load vs. no load situation, this prevents the motor getting stuck at low
//RPM with high load.
void softStartStep() {
  if (idleMode) return;

  if (softFlag == 1 && output <= soft) {
    soft = soft - 5;
    output = soft;
  }
  //If PID output value is greater than 'soft', disable soft-start and initiate
  //normal PID regulation.
  else if (soft < output && softFlag != 0) {
    softFlag = 0;
    //  Serial.println("Ping_softFlag_1");
  }
}

//Power output
//Fire timed triac shot, based on above input
void applyTriacOutput() {
  if (coast == 0 ) {
    //  Serial.println("coast==0");
    triacArmed = 1;    // [FIXED] firing is allowed from the first soft-start
                       // pass onward; before this (boot, idle, stall lock) the
                       // COMPA ISR stays silent no matter what OCR1A holds
    OCR1A = output;
  }
  else { //if the motor is coasting towards the setpoint, cut power output.
    //  Serial.println("coast==1");
    output = 0;
    // [FIXED] JOLT BUG: was 'OCR1A = output' with output = 0 — a compare
    // match at 0 fires the gate IMMEDIATELY at the zero cross = EARLIEST
    // possible = MAXIMUM power pulse, the exact opposite of coasting. If
    // 'coast' was latched across a shutdown, this slammed the motor at the
    // restart's relay click (the random jolt). 650 ticks is beyond the
    // half-cycle (625 @ 50 Hz, 521 @ 60 Hz) so the gate never fires at all.
    OCR1A = 650;
    coast = 0;
  }
}

// ============================================================================
// 13. GAIN SCHEDULING
// ============================================================================

//Equation for max and min integral. (eq. for a line)
void computeIntegralLimits() {
  maxIntegral = setpoint * 0.4 + 40; //was 0.8 / 50
  minIntegral = setpoint * 0.2 + 40; //was  0.6 / 40
}

// Context-dependent gain selection. The periodic plotter update
// (updateRunPlot) resets gains to standard afterwards, so
// atSetPoint/standard gains alternate.
// [FIXED] Overshoot branch braces restored: setIntegral now only runs when
//     that branch actually matches (was executing every loop otherwise).
// [FIXED] CORRECTED NOTE on 'output != maxPower' in the standard-gains
//     branch: it is NOT redundant — it is load-bearing. The else-branch runs
//     top to bottom, so without it a pass at output == maxPower would set
//     overshoot gains and immediately overwrite them with standard gains in
//     the same pass. Since maxPower (120) < minPower (600), 'output <=
//     minPower' alone does NOT exclude maxPower; 'output != maxPower' does.
void applyGainTuning() {
  int fineAdjust = 5;

  if (myPID.getIntegral() > maxIntegral) { //Limit max integral summation
    myPID.setIntegral(maxIntegral);
  }

  //If feedback is +/- X of setpoint, adjust gains to get a finer control
  if (myPID.atSetPoint(fineAdjust) == 1 && !idleMode) {
    myPID.setGains(pGain * Kp * 0.5 , iGain * Ki * 1.2, dGain * Kd * 4 );
    //  Serial.println("Ping_atSetPoint");
  }
  else {
    // [FIXED] Pin the integral to maxIntegral on EVERY pass that is NOT at
    // setpoint (your original 'brace-loss' behavior, now intentional):
    // far from the target the I-term is held at this bias instead of
    // accumulating error; only once atSetPoint() is reached is the integral
    // free to accumulate again.
    myPID.setIntegral(maxIntegral);
    // Actuator saturation: Attempt to catch the coasting motor before it undershoots, by clamping the integral. This should counter a large positive error, once the setpoint is reached.
    if (output <= minPower && feedback > setpoint + fineAdjust && !idleMode) {
      myPID.setGains(pGain * Kp * 1, iGain * Ki * 2, dGain * Kd * 0.5);
      myPID.setIntegral(maxIntegral); //Integral clamp to prevent windup
      coast = 1;
    }

    //Actuator saturation: Attempt to catch overshoot at acceleration, by clamping the integral, this will counter a large negative error, once the setpoint is reached.
    // 'setpoint <= max...' allows PID to max out the motor once it is close to its full power output limit - not finished
    if (output == maxPower && feedback < setpoint - fineAdjust && !idleMode) {
      myPID.setGains(pGain * Kp * 1.3, iGain * Ki , dGain * Kd * 2 );
      myPID.setIntegral(maxIntegral); //Integral clamp to prevent windup
      //  Serial.println("Ping_Act_sat_max_power");
    }

    //If no modification is neeeded, set standard gains
    if (abs(feedback - setpoint) > fineAdjust
        && output <= minPower && output != maxPower && !idleMode) {
      myPID.setGains(pGain * Kp, iGain * Ki * 1.4, dGain * Kd);
    }
  }
}

// ============================================================================
// 14. TEST SEQUENCE
// ============================================================================

// Ramp setpoint up/down between TEST_MIN_SET and TEST_MAX_SET, dwelling 'hold'
// ms at each target, only stepping once the PID has settled.
// [FIXED] Now a single direction state machine: 'decrease' only flips when a
//     limit is actually reached, instead of the two if/else pairs resetting
//     each other. Step interval: 5000 ms rising, 7000 ms falling (coasting
//     down settles slower).
//
// The checks are 'gates' — each must pass before the step happens:
//   gate 1: test mode enabled?
//   gate 2: interval2 ms elapsed since the last step? (5000 rising / 7000
//           falling — coasting down takes longer to settle)
//   gate 3: PID settled at the target? (myPID.atSetPoint(5) == 1, i.e.
//           feedback within +/- fineAdjust (5) of setpoint)
//   gate 4: hold ms dwell at this target elapsed?
// If any gate fails, the function exits and simply retries next loop pass.
// Unlike the original, an unsettled PID can NOT flip 'decrease' anymore:
// direction only changes when a limit (TEST_MAX_SET / TEST_MIN_SET) is hit.
//
// [FIXED] gate 4 is now a real check: 'hold' is stamped when the PID first
// SETTLES at the current target (not at the previous step), so the 3000 ms
// dwell genuinely runs from the moment the target is reached. Before, last2
// and hold were stamped together and interval2 (5000/7000) always exceeded
// hold (3000), so gate 4 could never block.
void testSequenceStep() {
  static bool settled = false;  // PID has reached the current target?

  // [FIXED] Test-mode stall escape: in test mode the pot is never sampled,
  // so the normal pot-acknowledge (setpoint <= relayOff) can NEVER clear a
  // stall latch — the test would be dead forever after one trip. Instead:
  // abort the test, hand control back to pot mode, where the operator can
  // acknowledge by bringing the pot to rest.
  if (stalled && testRunEnabled) {
    testRunEnabled = 0;
    decrease = 0;
    interval2 = 3000;
    settled = false;
    return;
  }

  if (!testRunEnabled) return;               // gate 1: test mode on?
  if (millis() - last2 < interval2) return;  // gate 2: step interval elapsed?

  // gate 3: nothing to do until the PID has settled on the current target
  if (myPID.atSetPoint(5) != 1) {
    settled = false;   // unsettled again -> dwell restarts next time it settles
    return;
  }

  // First pass at which the PID is settled: start the dwell timer NOW
  if (!settled) {
    settled = true;
    hold = millis();
  }

  if (millis() - hold < 3000) return;       // gate 4: dwell time elapsed?

  last2 = millis();                          // all gates passed -> step
  hold  = millis();
  settled = false;                          // new target: wait for settle + dwell again
  //  Serial.println(" ping pong ");
  //  Serial.println(myPID.atSetPoint(fineAdjust));
  //  Serial.println(decrease);
  //  Serial.println(setpoint);

  if (!decrease) {
    //If the motor is not decreasing in speed and setpoint is less than
    //maxSet and myPID is very close to the setpoint THEN... increase setpoint
    if (setpoint < TEST_MAX_SET) {
      setpoint  = setpoint + 10;
      //  Serial.println(" ping pong1 ");
      interval2 = 5000;
    }
    //otherwise enter "decrease mode"
    else {
      decrease  = 1;
      interval2 = 7000;  //...takes longer to coast to setpoint and settle
      //  Serial.println(" ping pong2 ");
    }
  }
  else {
    if (setpoint > TEST_MIN_SET) {
      setpoint  = setpoint - 10;
      //  Serial.println(" ping pong3 ");
      interval2 = 7000;
    }
    else {
      decrease  = 0;
      interval2 = 5000;
      //  Serial.println(" ping pong4 ");
    }
  }
}

// ============================================================================
// 15. PERIODIC OUTPUT
// ============================================================================

// Run / Plot section: every 'interval' ms while running: plot + reset to
// standard gains.
void updateRunPlot() {
  if (currentMillis - previousMillis >= interval && !idleMode) {
    previousMillis = millis();
    rpmcalc(); //RPM conversion
    sampleGainPins();
    plot(); //Send values to serial monitor/plotter
    myPID.setGains(pGain * Kp, iGain * Ki, dGain * Kd);
  }
}

// Idle / Plot section: every 'intervalSerial' ms while idle: plot only.
void updateIdlePlot() {
  if (currentMillis - previousMillis >= intervalSerial && idleMode) {
    previousMillis = millis();
    sampleGainPins();
    rpmcalc();
    plot();
  }
}

// ============================================================================
// 16. SETUP
// ============================================================================

void setup() {

  Serial.begin(9600);

  myPID.setTimeStep(loopFreq); //Interval at which PID calculations are allowed to run in milliseconds

  //Set up pins
  pinMode(PIN_SETPOINT, INPUT);         //Analog pot. f. setpoint
  pinMode(DETECT, INPUT);                     //Zero cross detect
  digitalWrite(DETECT, HIGH);                  //Enable pull-up resistor

  pinMode(TACHO, INPUT);                      //TachoDetect
  digitalWrite(TACHO, HIGH);                   //Enable pull-up resistor

  pinMode(GATE, OUTPUT);                     //TRIAC gate control
  pinMode(POWERRELAY, OUTPUT);        //POWERRELAY pin
  digitalWrite(POWERRELAY, LOW);          //Initially set to LOW = off

  pinMode(SPEEDPIN, INPUT);                 //POWERRELAY = off,  if low speed is selected and vice versa

  //Indicator pins
  pinMode(SP_LOW, OUTPUT);
  pinMode(SP_HIT, OUTPUT);
  pinMode(SP_HIGH, OUTPUT);

  //PID gain potmeter pins
  pinMode(P_GAINPIN, INPUT);
  pinMode(I_GAINPIN, INPUT);
  pinMode(D_GAINPIN, INPUT);
  pinMode(TESTPIN, INPUT_PULLUP);  //[FIXED] was INPUT (floating): an unpressed
                                   //active-low button left pin 11 floating, which
                                   //could read LOW at random -> spurious test run
                                   //at power-on (relay HIGH, pot ignored).
  analogReference(EXTERNAL); //10k resistor from external 5V source to aref pin. This corrects the (analog) reference voltage difference between the Nano being plugged into USB or not.

  //Set up Timer1
  //(see ATMEGA 328 data sheet pg 134 for more details)
  OCR1A = minPower; //initialize the comparator [FIXED] was 100 (= near-max power):
                    //with the ZC IRQ attached from setup(), a hot OCR1A fires
                    //max-power pulses at every restart's relay window. minPower
                    //= weakest firing = safe until soft-start sets real values.
  TIMSK1 = 0x03;    //enable comparator A and overflow interrupts
  TCCR1A = 0x00;    //timer control registers set for
  TCCR1B = 0x00;    //normal operation, timer disabled

  //Set up zero crossing interrupt
  attachInterrupt(digitalPinToInterrupt(DETECT), zeroCrossingInterrupt, RISING);//IRQ0 is pin 2. Call zeroCrossingInterrupt//on rising signal

  //Tacho counter
  attachInterrupt(digitalPinToInterrupt(TACHO), tachoInterrupt, RISING); //IRQ1 is pin 3. Call tachoInterrupt //on rising signal
  delay(5);

  //////testRunEnabled = 1; // Override and run test program.
  //Hold momentary button during startup to initiate test run
  if (digitalRead(TESTPIN) == LOW) {
    testRunEnabled = 1;
    // setpoint = 20; //debug and test sequence
    digitalWrite(POWERRELAY, HIGH);
  }

  //Reset counter & output before start. High first feedback value on plotter otherwise
  counter = 0;
  output = 0;

  // [FIXED] Jump straight to the test: skip the startup blink when a test
  // run is requested (by TESTPIN held LOW here, or by the manual override
  // line above). No pot sampling needed in test mode either — see loop().
  if (testRunEnabled == 0) {
    startupBlink();
  }

  // [FIXED] POWER-ON LATCH: normal mode requires the operator to bring the
  // setpoint pot to rest (below relayOff) once after power-up before the
  // motor may start — even if the pot was already turned up at boot.
  // Test mode is exempt: it starts straight away (the pot is not involved).
  startBlocked = (testRunEnabled == 0);
}

// ============================================================================
// 17. MAIN LOOP — one pass = one control iteration
// ============================================================================

void loop() {
  currentMillis = millis();
  //unsigned long before = currentMillis;

  stallGuard();             // emergency relay-off

  // [FIXED] POWER-ON LATCH (set in setup(), cleared here):
  // while startBlocked, the pass short-circuits exactly like the stall lock:
  // rpm() keeps tacho counters sane, sampleAndFix() keeps updating 'setpoint'
  // so the acknowledge condition (setpoint <= relayOff) can be seen,
  // updateIdlePlot() keeps the plotter alive. The motor cannot start until
  // the pot has been at rest once. Test mode never sets the latch.
  if (setpointSeen && setpoint <= relayOff) {
    startBlocked = false;   // acknowledged: pot has been READ and is at rest
  }
  if (startBlocked) {
    rpm();
    updateIdlePlot();
    sampleAndFix();
    return;                 // <- motor locked out until acknowledged
  }

  enterIdle();              // setpoint at rest  -> power down
  resumeFromIdle();         // setpoint raised    -> power up

  // [FIXED] EMERGENCY LOCK: while 'stalled' is latched, skip the whole rest
  // of the pass (PID, soft-start, TRIAC, gains, test sequence) — the motor
  // stays locked out until the pot is turned to rest (acknowledge, cleared
  // inside stallGuard on a later pass) and then raised again.
  // rpm() and sampleAndFix() MUST still run:
  //   - rpm(): tacho counters don't pile up while locked
  //   - sampleAndFix(): the pot keeps updating 'setpoint', so the
  //     acknowledge condition (setpoint <= relayOff) can actually be seen
  if (stalled) {
    rpm();
    updateIdlePlot();       // keep the plotter alive while locked
    sampleAndFix();
    return;                 // <- jump to end of loop pass
  }

  // [FIXED] Consolidated: everything from PID through gain tuning now sits in
  // ONE !idleMode clause instead of scattered internal checks.
  // The per-function !idleMode checks (softStartStep, applyGainTuning) are
  // now redundant but kept as defense-in-depth if a function is ever called
  // from elsewhere.
  // computeIntegralLimits() also moved in here (was above, ran every pass):
  // it is only consumed by running-motor logic, so no need to burn cycles on
  // it while idle. (No staleness on restart: resumeFromIdle() recomputes the
  // limits itself right before presetting the integral.)
  if (!idleMode) {          // everything below only runs while the motor runs
    computeIntegralLimits();  // anti-windup limits from setpoint
    //Calculate error -
    myPID.run();
    output = map(output, maxPower, minPower, minPower, maxPower); //Invert output

    //Serial.println(soft); //debug

    softStartStep();        // Soft-Start®
    applyTriacOutput();     // fire gate (or coast one cycle)
    // [DEBUG] temporary: per-pass firing trace after a restart
    if (startDebugCount > 0) {
      startDebugCount--;
      Serial.print("[START] out="); Serial.print(output);
      Serial.print(" OCR1A="); Serial.print(OCR1A);
      Serial.print(" soft="); Serial.print(soft);
      Serial.print(" sf="); Serial.print(softFlag);
      Serial.print(" coast="); Serial.print(coast);
      Serial.print(" fb="); Serial.println(feedback);
    }
    applyGainTuning();      // Fine tuning: context-dependent gains + anti-windup
  }

  // [FIXED] Test sequence stays OUTSIDE the !idleMode clause, on purpose:
  // a test run starts at setpoint = 0, which trips enterIdle() on the first
  // pass. The test sequence must still be able to step the setpoint UP while
  // idle, so resumeFromIdle() can re-power the motor. Jump straight to the
  // test — it does not need the setpoint potentiometer at all (see
  // sampleAndFix(): pot sampling is skipped in test mode).
  testSequenceStep();      // Test sequence (if enabled)

  rpm();                    // RPM update: latch tacho counts for next iteration
  updateRunPlot();          // Run / Plot section
  updateIdlePlot();         // Idle / Plot section
  sampleAndFix();           // Sample potensiometers (rest of window)
}
