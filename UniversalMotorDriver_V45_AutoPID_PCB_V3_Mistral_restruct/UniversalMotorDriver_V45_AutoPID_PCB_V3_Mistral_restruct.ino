// ============================================================================
// TRIAC phase-angle PID motor controller — READABILITY RESTRUCTURE
// ============================================================================


#include <avr/io.h>
#include <avr/interrupt.h>
#include <AutoPID.h>  //v1.0.3
#include <Wire.h>

// ============================================================================
// 1. PINS
// ============================================================================

#define DETECT 2                   	//Zero cross detect from optocoupler
#define GATE 12                     //TRIAC gate
#define PULSE 4                     //Trigger pulse width (counts)
#define TACHO 3                    	//Tacho interupt
#define POWERRELAY 6          		//Pin to enable/disable power to motor
#define SPEEDPIN 5               	//Pin to sense if high or low speed is enabled
#define SP_LOW 8                	//Led feedback low
#define SP_HIT 9                    //Led feedback hit
#define SP_HIGH 10               	//Led feedback high
#define LOWSPDPIN 4            		//Pin/Led to indicate low speed
#define PIN_SETPOINT A0      		//Setpoint potmeter
#define P_GAINPIN A1            	//'P gain' potentiometer
#define I_GAINPIN A2             	//'I gain' potentiometer
#define D_GAINPIN A3           		//'D gain' potentiometer
#define TESTPIN 11                	//test pin

// ============================================================================
// 2. MOTOR & PID TUNING
// ============================================================================

// Motor settings. 
#define maxPower 120 //Minimum microseconds from zero cross detection. =80 -> largest power output.
#define minPower 550 //Maximum microseconds from zero cross detection. =550 -> smallest power output. Prev. was 600. Too close to zero cross and spurcious triggering starts appearing. ZC ≈ 610.
// NOTE: in this controller LOWER output value = EARLIER firing = MORE power.

#define Kp 1 //high Tq =5 | low Tq =25
#define Ki 1 //high Tq =3 | low Tq =3
#define Kd 1 //high Tq =3 | low Tq =0.01

double maxFastSetpoint = 190; //Used for remapping analog setpoint input - highly motor/application dependent
double maxSlowSetpoint = 190;

int relayOff = 5; 			//Decides when the motor/control is at rest. Value will be compared to setpoint, to turn on and off power relay (to motor).
int resumeMargin = 2; 		//Restart only above relayOff + resumeMargin, so setpoint noise around relayOff can't chatter the relay
double pGainRange = 50; 	//Range for which xGain will be mapped from analog input
double iGainRange = 10;
double dGainRange = 5;

////27-12-2020: Set up for Motor 2, loaded.
////PID settings, gains & other runtime parameters
////0-80VAC (80 <= output <=100) is a sensitive zone? increased inductance in motor means increased time (100ms from ZC = lower power output - Highly motor and application dependent.
//#define maxPower 100          //Minimum microseconds from zero cross detection. =80 -> largest power output.
//#define minPower 550          //Maximum microseconds from zero cross detection. =550 -> smallest power output. Too close to zero cross and spurcious triggering ensues. ZC ≈ 610.
//#define Kp 20                 //high Tq=5 | low Tq=25
//#define Ki 3                  //high Tq=3 | low Tq=3
//#define Kd 2                  //high Tq=3 | low Tq=0.01
//double maxFastSetpoint = 100; //Used for remapping analog setpoint input - motor/application dependent
//double maxSlowSetpoint = 80;


// ============================================================================
// 3. TIMING
// ============================================================================

//Constants that won't change:
const unsigned long interval = 50;    //Interval to sample & print to serial and/or display
const unsigned long loopFreq = 60;    //Determines the loop frequency. Use remaining ms of loop to sample and average setpoint and feedback
unsigned long intervalSerial = 1000;  //Timing for serial monitor/plotter (idle period)

//EMERGENCY SHUTDOWN
unsigned long interval3 = 50;

// ============================================================================
// 4. TEST SEQUENCE
// ============================================================================

//TEST SETTINGS
const int TEST_MIN_SET = 20;                    //Setpoint interval: lowest test setpoint
const int TEST_MAX_SET = 60;                    //Setpoint interval: highest test setpoint
const int TEST_STEP = 10;                       //Setpoint change per step
const int TEST_SETTLE_BAND = 5;                 //PID counts as settled when feedback is within +/- this of the setpoint
const unsigned long TEST_DWELL_MS = 1000;       //Hold time at each target once settled
const unsigned long TEST_STEP_UP_MS = 1000;     //Minimum time between steps while rising
const unsigned long TEST_STEP_DOWN_MS = 4000;   //Minimum time between steps while falling (coasting down takes longer to settle)
const unsigned long TEST_FIRST_STEP_MS = 3000;  //Delay before the first step, and after the bottom turnaround

//TEST LOOP SECTION
unsigned long last2 = 0;       
int decrease = 0;
unsigned long interval2 = TEST_FIRST_STEP_MS; 
bool testRunEnabled = 0; 	//Do test run or not. HW button is sampled during setup().
unsigned long hold = 0; 	//Time the PID first settled at the current target (unsigned long: millis() overflows an int after 32.7 s)

// ============================================================================
// 5. RUNTIME STATE
// ============================================================================

//CONTROL VARIABLES
volatile uint16_t counter = 0;      	//Volatile = subject to 'sudden changes' - tacho pulse counter
double RPM;                             //Real rpm variable
double rpmcount;                     	//Temporary rpm pulse counter
double setpoint = 0;
double feedback = 0;
double prevFeedback = 0;
double prevSetpoint = 0;   				//setpoint last pass: used to tell a stall from a commanded slowdown
double output;                          //Inverted PID value that is actually fired (derived from pidRaw each pass)
double pidRaw = maxPower;               //raw AutoPID output (maxPower..minPower). maxPower here inverts to minPower = weakest firing
double ledThreshold = 3;           		//Thredshold for led indicators (renamed from 'thredshold')
bool softFlag = 1;                     	//Whether or not the motor is soft starting. Motor is off at boot, soft start is pending
bool idleMode = 1;                    	//Whether to idle or send data (renamed from serialOutPause: 1 = motor at rest)
bool coast = 0;                         //Whether the motor is coasting or not
volatile bool triacArmed = 0;           
bool stalled = 0;                      	//Whether the stall guard has tripped (1 = latched emergency stop)
bool startBlocked = 1;                 	//Power-on latch: motor stays off until pot is brought to rest (skipped in test mode)
bool setpointSeen = 0;                 	//Set once the pot has been sampled at least once (guards the acknowledge)
int TACHOPULSES = 8;            		//No. of pulses per rev.
double pGain;                           //Proportional gain from potentiometer
double iGain;                           //Integral gain from potentiometer
double dGain;                           //Derivitive gain from potentiometer
double soft = minPower;           		//Max. power output at soft start of motor. Starts at the weakest value (motor off at boot)
double setpoint_holder = 0;     		//Setpoint value holder for averaging setpoint samples from potentiometer
unsigned long lastTachoMicros;    		//Value for filtering tacho-signals

double maxIntegral;  					//Recomputed each loop from setpoint. Depends on application and setup in 'gain scheduling'
double minIntegral;

unsigned long previousMillis = 0;    	//run/plot timer
unsigned long previousMillis1 = 0;  	//stall-guard timer
unsigned long last = 0;             	//sampleAndFix window
unsigned long currentMillis = 0;
double windowMs = loopFreq;  			//actual elapsed ms of the last sampling window (used by rpmcalc)

// ============================================================================
// 6. UTILITY
// ============================================================================

//Map 'double' values, instead of regular 'map' which uses 'int' values
// NOTE: f/0 if b == a; callers must guarantee a != b.
double fmap(double x, double a, double b, double c, double d)
{
  double f = (x - a) / (b - a) * (d - c) + c;  
  return f;
}

double mapf(double x, double in_min, double in_max, double out_min, double out_max)
{
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

// Hard clamp: OCR1A can NEVER leave [maxPower..minPower]. On this
// hardware anything above minPower (up to the full-cycle reset) fires in the
// next half-cycle, so no caller may ever put such a value into the register.
void setFiring(uint16_t v) {
  if (v < maxPower) v = maxPower;
  if (v > minPower) v = minPower;
  noInterrupts();
  OCR1A = v;
  interrupts();
}

// ============================================================================
// 7. PID INSTANCE
// ============================================================================

//PID SETUP
// Input/output variables passed by reference, so they are updated automatically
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
AutoPID myPID(&feedback, &setpoint, &pidRaw, maxPower, minPower, Kp, Ki, Kd);

// ============================================================================
// 8. INTERRUPT SERVICE ROUTINES
// ============================================================================

void zeroCrossingInterrupt() {  //Zero cross detect
  TCCR1B = 0x04;                //Start timer with divide by 256 input
  TCNT1 = 0;                    //Reset timer - count from zero
}

ISR(TIMER1_COMPA_vect) {        //Comparator match
  if (!triacArmed) {            //Firing disabled: no gate activity at all,
    TCCR1B = 0x00;              //keep the timer stopped until soft-start arms it
    return;
  }
  digitalWrite(GATE, HIGH);     //Set TRIAC gate to high
  TCNT1 = 65536 - PULSE;        //Trigger pulse width
}

ISR(TIMER1_OVF_vect) {          //Timer1 overflow
  digitalWrite(GATE, LOW);      //Turn off TRIAC gate
  TCCR1B = 0x00;                //Disable timer stops unintended triggers
}

//TACHO COUNT
//Count interrupts from tacho w/ software fix for noise and micros() rollover  <--Note: important or the motor will take off after 72mins of being on
void tachoInterrupt() {
  unsigned long tachoMicros = micros();
  if ((tachoMicros - lastTachoMicros) > 200) { //More than X micro seconds between (~0V) tacho interupts to filter out noise peaks that trigger an interupt. Software fix.
    //500uS corresponds to ~110 feedback pulses
    counter++;
    lastTachoMicros = tachoMicros;
  }
}

// ============================================================================
// 9. FEEDBACK & SETPOINT SAMPLING
// ============================================================================

//RPM CONVERSION
void rpmcalc() {
  // RPM verified on hardware 2026-12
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

//SAMPLE AND MAP GAIN PINS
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
  double avgCount = 0;
  double setpointAvg = 0;
  unsigned long windowStart = millis();   
  last = windowStart;
  noInterrupts();           
  counter = 0;              
  interrupts();             

  while (millis() - windowStart <= loopFreq) {


    if (testRunEnabled == 0) {
      double SETAVG = analogRead(PIN_SETPOINT) ;
      setpointAvg += SETAVG;
    }

    double cntNow;
    noInterrupts();
    cntNow = counter;
    interrupts();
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
    feedback = feedback + w * (cntNow - feedback) ;   

    //feedback = feedbackAvg / avgCount;
    if (testRunEnabled == 0) {
      setpoint_holder = setpointAvg / avgCount;
      mapSetpoint(); //Map setpoint from 0-1024 to min/max setpoint
      setpoint = setpoint_holder;
      setpointSeen = true;  //Pot has been read at least once
    }
  }

  noInterrupts();
  rpmcount = counter;
  interrupts();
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

  Serial.print(0);      	//Format plotter set initial max
  Serial.print("  ");
  Serial.print(110);  		//Format plotter, set initial max
  Serial.print("  ");
  Serial.print(setpoint);
  Serial.print("  ");
  Serial.print(feedback); 	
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
  int plotRpm = RPM / 100; //For better readability
  Serial.println(plotRpm);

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
  bool feedbackLow        = (feedback < setpoint * 0.25);
  bool notRecovering      = ((feedback - prevFeedback) < 1); // motor NOT accelerating
                                                             // out of the low zone

  // 3 consecutive low-feedback passes (~180 ms) with a stable setpoint.
  static int lowFbCount = 0;
  if (motorShouldRun && softFlag == 0 && setpointStable && feedbackLow && notRecovering) {
    lowFbCount++;
  }
  else {
    lowFbCount = 0;
  }
  bool levelStall         = (lowFbCount >= 3);
  
// EMERGENCY SHUTDOWN — same steps as enterIdle(), plus the latch.
  if (motorShouldRun && rearmTimeElapsed && levelStall) {
    previousMillis1 = millis();                      	// re-arm the 50 ms timer
    triacArmed = 0;    									// hard-disarm the gate FIRST: from here the COMPA ISR cannot fire it
    detachInterrupt(digitalPinToInterrupt(DETECT));  	// stop firing the TRIAC
    setFiring(minPower);  
    output = minPower;   
    pidRaw = maxPower; 
    myPID.reset();
    digitalWrite(GATE, LOW);                         	// gate low, no stray pulses
    delay(20);                                       	// let the (inductive) TRIAC current die out before the relay opens
    digitalWrite(POWERRELAY, LOW);                   	// cut power to the motor
    soft = minPower;   									// next start ramps up from least power again
    softFlag = 1;
    idleMode = 1;
    stalled = 1;      									// latch: block restart until pot is turned to rest
    //  Serial.println("Ping_STALL_TRIP");
  }

  // Remember this pass's values for the next comparison.
  prevFeedback = feedback;
  prevSetpoint = setpoint;
}

// Setpoint dropped to "rest" -> cut power, reset PID, enter idle.
// Cut off power (turn POWERRELAY off (LOW)) if setpoint is below relayOff, to
// avoid jitter at rest. Reset PID.
void enterIdle() {
  if (setpoint <= relayOff && !idleMode) {
    triacArmed = 0;    
    detachInterrupt(digitalPinToInterrupt(DETECT));
    setFiring(minPower);  
    output = minPower;   
    pidRaw = maxPower; 
    myPID.reset();
    digitalWrite(GATE, LOW);
    delay(20);         									// gate off first, relay opens 20 ms later (see stallGuard)
    digitalWrite(POWERRELAY, LOW);
    soft = minPower;
    softFlag = 1;
    idleMode = 1;
    delay(500); 
    //  Serial.println("Ping_idle_set");
  }
}

// Restart needs setpoint > relayOff + resumeMargin (hysteresis).
void resumeFromIdle() {
  if (setpoint > relayOff + resumeMargin && idleMode && !stalled) {
    digitalWrite(POWERRELAY, HIGH);
    delay(150);
    setFiring(minPower);  
    attachInterrupt(digitalPinToInterrupt(DETECT), zeroCrossingInterrupt, RISING);
    delay(1);
    idleMode = 0;
  }
}

// ============================================================================
// 12. SOFT-START® & POWER OUTPUT
// ============================================================================

//Soft-Start®
//If 'output' value is less (=higher power output) than 'soft', decrease 'soft'
//by X, increasing soft-start power output.
//In a load vs. no load situation, this prevents the motor getting stuck at low
//RPM with high load.
void softStartStep() {
  if (idleMode) return;

  if (softFlag == 1 && output <= soft) {
    if (soft <= maxPower) {
      softFlag = 0;
    }
    else {
      soft = constrain(soft - 5, maxPower, minPower);   
      output = soft;
    }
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
    setFiring((uint16_t)output);   
    triacArmed = 1;    
  }
  else { //if the motor is coasting towards the setpoint, cut power output.
    //  Serial.println("coast==1");
    output = minPower;   
    triacArmed = 0;
    setFiring(minPower);   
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

// Context-dependent gain selection.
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
//
// The checks are 'gates' — each must pass before the step happens:
//   gate 1: test mode enabled?
//   gate 2: interval2 ms elapsed since the last step? (eg 5000 rising / 7000
//           falling — coasting down takes longer to settle)
//   gate 3: PID settled at the target? (myPID.atSetPoint(TEST_SETTLE_BAND) == 1, i.e.
//           feedback within +/- fineAdjust (5) of setpoint)
//   gate 4: hold ms dwell at this target elapsed?
// If any gate fails, the function exits and simply retries next loop pass.

void testSequenceStep() {
  static bool settled = false;  // PID has reached the current target?

  if (!testRunEnabled) return;               // gate 1: test mode on?
  if (millis() - last2 < interval2) return;  // gate 2: step interval elapsed?

  // gate 3: nothing to do until the PID has settled on the current target
  if (myPID.atSetPoint(TEST_SETTLE_BAND) != 1) {
    settled = false;   // unsettled again -> dwell restarts next time it settles
    return;
  }

  // First pass at which the PID is settled: start the dwell timer NOW
  if (!settled) {
    settled = true;
    hold = millis();
  }

  if (millis() - hold < TEST_DWELL_MS) return;       	// gate 4: dwell time elapsed?

  last2 = millis();                          	// all gates passed -> step
  hold  = millis();
  settled = false;                          	// new target: wait for settle + dwell again

  if (!decrease) {
    //If the motor is not decreasing in speed and setpoint is less than
    //maxSet and myPID is very close to the setpoint THEN... increase setpoint
    if (setpoint < TEST_MAX_SET) {
      setpoint  = setpoint + TEST_STEP;
      //  Serial.println(" ping pong1 ");
      interval2 = TEST_STEP_UP_MS;
    }
    //otherwise enter "decrease mode"
    else {
      decrease  = 1;
      interval2 = TEST_STEP_DOWN_MS;  //...takes longer to coast to setpoint and settle
      //  Serial.println(" ping pong2 ");
    }
  }
  else {
    if (setpoint > TEST_MIN_SET) {
      setpoint  = setpoint - TEST_STEP;
      //  Serial.println(" ping pong3 ");
      interval2 = TEST_STEP_DOWN_MS;
    }
    else {
      decrease  = 0;
      interval2 = TEST_FIRST_STEP_MS;
      //  Serial.println(" ping pong4 ");
    }
  }
}

// ============================================================================
// 15. PERIODIC OUTPUT
// ============================================================================

// Run / Plot section: every 'interval' ms while running: RPM, gain pots, plot.

void updateRunPlot() {
  if (currentMillis - previousMillis >= interval && !idleMode) {
    previousMillis = millis();
    rpmcalc(); //RPM conversion
    sampleGainPins();
    plot(); //Send values to serial monitor/plotter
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

  Serial.begin(57600);

  myPID.setTimeStep(loopFreq); 				//Interval at which PID calculations are allowed to run in milliseconds

  //Set up pins
  pinMode(PIN_SETPOINT, INPUT);         	//Analog pot. f. setpoint
  pinMode(DETECT, INPUT);                  	//Zero cross detect
  digitalWrite(DETECT, HIGH);             	//Enable pull-up resistor

  pinMode(TACHO, INPUT);                  	//TachoDetect
  digitalWrite(TACHO, HIGH);                //Enable pull-up resistor

  pinMode(GATE, OUTPUT);                    //TRIAC gate control
  pinMode(POWERRELAY, OUTPUT);        		//POWERRELAY pin
  digitalWrite(POWERRELAY, LOW);          	//Initially set to LOW = off
  pinMode(SPEEDPIN, INPUT);                 //POWERRELAY = off,  if low speed is selected and vice versa

  //Indicator pins
  pinMode(SP_LOW, OUTPUT);
  pinMode(SP_HIT, OUTPUT);
  pinMode(SP_HIGH, OUTPUT);

  //PID gain potmeter pins
  pinMode(P_GAINPIN, INPUT);
  pinMode(I_GAINPIN, INPUT);
  pinMode(D_GAINPIN, INPUT);
  
  //Test button
  pinMode(TESTPIN, INPUT_PULLUP);  	
  analogReference(EXTERNAL); 				//10k resistor from external 5V source to aref pin. This corrects the reference voltage difference between the Nano being plugged into USB or not.

  //Set up Timer1
  //(see ATMEGA 328 data sheet pg 134 for more details)
  OCR1A = minPower; //initialize the comparator:
                    //with the ZC IRQ attached from setup(), a hot OCR1A fires
                    //max-power pulses at every restart's relay window. minPower
                    //= weakest firing = safe until soft-start sets real values.
  TIMSK1 = 0x03;    //enable comparator A and overflow interrupts
  TCCR1A = 0x00;    //timer control registers set for
  TCCR1B = 0x00;    //normal operation, timer disabled


  //Tacho counter
  attachInterrupt(digitalPinToInterrupt(TACHO), tachoInterrupt, RISING); //IRQ1 is pin 3. Call tachoInterrupt //on rising signal
  delay(5);

  //Hold momentary button during startup to initiate test run
  if (digitalRead(TESTPIN) == LOW) {
    testRunEnabled = 1;
    // setpoint = 20; //debug and test sequence
  }

  //Reset counter & output before start. High first feedback value on plotter otherwise
  noInterrupts();   
  counter = 0;
  interrupts();
  output = minPower;   

  if (testRunEnabled == 0) {
    startupBlink();
  }

  // POWER-ON LATCH: normal mode requires the operator to bring the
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

  stallGuard();             // emergency relay-off

  if (stalled && testRunEnabled) {
    testRunEnabled = 0;
    decrease = 0;
    interval2 = TEST_STEP_UP_MS;
  }

  // while startBlocked, the pass short-circuits exactly like the stall lock:
  // sampleAndFix() keeps updating 'setpoint'
  // so the acknowledge condition (setpoint <= relayOff) can be seen,
  // updateIdlePlot() keeps the plotter alive. The motor cannot start until
  // the pot has been at rest once. Test mode never sets the latch.
  if (setpointSeen && setpoint <= relayOff) {
    startBlocked = false;   // acknowledged: pot has been READ and is at rest
  }
  if (startBlocked) {
    updateIdlePlot();
    sampleAndFix();
    return;                 // <- motor locked out until acknowledged
  }

  enterIdle();              // setpoint at rest  -> power down
  resumeFromIdle();         // setpoint raised    -> power up

  //   - sampleAndFix(): the pot keeps updating 'setpoint', so the
  //     acknowledge condition (setpoint <= relayOff) can actually be seen
  if (stalled) {
    updateIdlePlot();       	// keep the plotter alive while locked
    sampleAndFix();
    return;                 	// <- jump to end of loop pass
  }

  if (!idleMode) {          	// everything below only runs while the motor runs
    computeIntegralLimits();  	// anti-windup limits from setpoint
    applyGainTuning();      
    //Calculate error -
    myPID.run();
    output = constrain(maxPower + minPower - pidRaw, maxPower, minPower);
    softStartStep();        // Soft-Start®
    applyTriacOutput();     // fire gate (or coast one cycle)
  }

  testSequenceStep();      	// Test sequence (if enabled)

  updateRunPlot();          // Run / Plot section
  updateIdlePlot();         // Idle / Plot section
  sampleAndFix();           // Sample potensiometers (rest of window)
}
