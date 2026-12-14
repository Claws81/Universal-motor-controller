///////////////////////////////////////////////////////////////
// 1. INCLUDES
///////////////////////////////////////////////////////////////

#include <avr/io.h>
#include <avr/interrupt.h>
#include <AutoPID.h>
#include <Wire.h>


///////////////////////////////////////////////////////////////
// 2. PIN DEFINITIONS
///////////////////////////////////////////////////////////////

// Zero cross detect from optocoupler
#define DETECT 2

// TRIAC gate
#define GATE 12

// Trigger pulse width (counts)
#define PULSE 4

// Tacho interrupt
#define TACHO 3

// Pin to enable/disable power to motor
#define POWERRELAY 6

// Pin to sense if high or low speed is enabled
#define SPEEDPIN 5

// LED feedback indicators
#define SP_LOW   8
#define SP_HIT   9
#define SP_HIGH 10

// Pin/LED to indicate low speed
#define LOWSPDPIN 4

// Setpoint potentiometer
#define PIN_SETPOINT A0

// PID gain potentiometers
#define P_GAINPIN A1
#define I_GAINPIN A2
#define D_GAINPIN A3

// Test pin
#define TESTPIN 11


///////////////////////////////////////////////////////////////
// 3. GLOBAL CONTROL VARIABLES
///////////////////////////////////////////////////////////////

// Volatile = subject to 'sudden changes' - zero cross counter
volatile double counter;

// Real rpm variable
double RPM;

// Temporary rpm pulse counter
double rpmcount;

double setpoint = 0;
double feedback = 0;
double prevFeedback = 0;
double output;

// Threshold for LED indicators
double thredshold = 3;

// Whether or not the motor is soft starting
bool softFlag = 0;

// Whether to idle or send data
bool serialOutPause = 0;

// Whether the motor is coasting or not
bool coast = 0;

// No. of pulses per rev.
int TACHOPULSES = 8;

// Max. value of integral summation
double Integral;

// Proportional gain from potentiometer
double pGain;

// Integral gain from potentiometer
double iGain;

// Derivative gain from potentiometer
double dGain;

// Max. power output at soft start of motor. Will be defined in idle loop
double soft;

// Setpoint value holder for averaging setpoint samples from potentiometer
double setpoint_holder = 0;

// Value for filtering tacho-signals
double lastTachoMicros;

double currentMillis;


///////////////////////////////////////////////////////////////
// 4. TIMING VARIABLES
///////////////////////////////////////////////////////////////

// Timing for serial monitor/plotter
double previousMillis = 0;
double previousMillis1 = 0;
double previousMillis2 = 0;
double last = 0;
double intervalSerial = 1000;

// Emergency shutdown
int interval3 = 50;

// Constants that won't change
const int interval = 50;     // interval to sample & print to serial and/or display
const int loopFreq = 60;     // determines the loop frequency


///////////////////////////////////////////////////////////////
// 5. MOTOR & PID CONSTANTS
///////////////////////////////////////////////////////////////

// Minimum microseconds from zero cross detection. =80 -> largest power output.
#define maxPower 120

// Maximum microseconds from zero cross detection. =550 -> smallest power output.
#define minPower 600

// PID gains
#define Kp 1
#define Ki 1
#define Kd 1

// Used for remapping analog setpoint input - highly motor/application dependent
double maxFastSetpoint = 190;
double maxSlowSetpoint = 190;

// Decides when the motor/control is at rest
int relayOff = 5;

// Range for which xGain will be mapped from analog input
double pGainRange = 50;
double iGainRange = 10;
double dGainRange = 5;


///////////////////////////////////////////////////////////////
// 6. TEST LOOP VARIABLES
///////////////////////////////////////////////////////////////

double last2 = 0;
int decrease = 0;
double interval2 = 3000;

// Do test run or not. HW button is sampled during setup()
bool testRunEnabled = 0;

// Holding time at each target
int hold = 3000;


///////////////////////////////////////////////////////////////
// 7. UTILITY FUNCTIONS
///////////////////////////////////////////////////////////////

// Map 'double' values, instead of regular 'map' which uses 'int' values
double fmap(double x, double a, double b, double c, double d)
{
  double f = x / (b - a) * (d - c) + c;
  return f;
}

double mapf(double x, double in_min, double in_max, double out_min, double out_max)
{
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}


///////////////////////////////////////////////////////////////
// 8. PID SETUP
///////////////////////////////////////////////////////////////

// input/output variables passed by reference, so they are updated automatically
AutoPID myPID(&feedback, &setpoint, &output, maxPower, minPower, Kp, Ki, Kd);


///////////////////////////////////////////////////////////////
// 9. INTERRUPT SERVICE ROUTINES
///////////////////////////////////////////////////////////////

// Zero cross detect
void zeroCrossingInterrupt() {
  // Start timer with divide by 256 input
  TCCR1B = 0x04;

  // Reset timer - count from zero
  TCNT1 = 0;
}

// Comparator match
ISR(TIMER1_COMPA_vect) {
  // Set TRIAC gate to high
  digitalWrite(GATE, HIGH);

  // Trigger pulse width
  TCNT1 = 65536 - PULSE;
}

// Timer1 overflow
ISR(TIMER1_OVF_vect) {
  // Turn off TRIAC gate
  digitalWrite(GATE, LOW);

  // Disable timer stops unintended triggers
  TCCR1B = 0x00;
}

// Count interrupts from tacho w/ software fix for noise and micros() rollover
void tachoInterrupt() {
  double tachoMicros = micros();

  // More than X microseconds between tacho interrupts to filter noise peaks
  if (abs((tachoMicros - lastTachoMicros)) > 200) {
    counter++;
    lastTachoMicros = tachoMicros;
  }
}


///////////////////////////////////////////////////////////////
// 10. RPM FUNCTIONS
///////////////////////////////////////////////////////////////

void rpm() {
  // tacho pulses between RPM calculations
  rpmcount = counter;

  // Reset tacho counter
  counter = 0;
}

void rpmcalc() {
  // (Pulses per 'loopfreq' / pulses per revolution) * 1000
  RPM = (rpmcount / TACHOPULSES) * 1000;
}


///////////////////////////////////////////////////////////////
// 11. INDICATOR LEDS
///////////////////////////////////////////////////////////////

void indicator() {
  // If feedback is lower than (setpoint - threshold)
  feedback < (setpoint - thredshold)
    ? digitalWrite(SP_LOW, HIGH)
    : digitalWrite(SP_LOW, LOW);

  feedback > (setpoint + thredshold)
    ? digitalWrite(SP_HIGH, HIGH)
    : digitalWrite(SP_HIGH, LOW);

  feedback >= (setpoint - thredshold) && feedback <= (setpoint + thredshold)
    ? digitalWrite(SP_HIT, HIGH)
    : digitalWrite(SP_HIT, LOW);
}


///////////////////////////////////////////////////////////////
// 12. GAIN SAMPLING
///////////////////////////////////////////////////////////////

void sampleGainPins() {
  pGain = analogRead(P_GAINPIN);
  iGain = analogRead(I_GAINPIN);
  dGain = analogRead(D_GAINPIN);

  // 0-x = low speed mode
  pGain = mapf(pGain, 0, 1023, 0, pGainRange);
  iGain = mapf(iGain, 0, 1023, 0, iGainRange);
  dGain = mapf(dGain, 0, 1023, 0, dGainRange);
}


///////////////////////////////////////////////////////////////
// 13. SERIAL PLOT OUTPUT
///////////////////////////////////////////////////////////////

void plot() {
  int plotOutput = output;

  if (plotOutput == 0) {
    plotOutput = minPower;
  }

  // 0-x = low speed mode
  plotOutput = fmap(plotOutput, 0, minPower, 100, 0);

  Serial.print(0);
  Serial.print("  ");
  Serial.print(110);
  Serial.print("  ");
  Serial.print(setpoint);
  Serial.print("  ");
  Serial.print(feedback);
  Serial.print("  ");
  Serial.print((plotOutput / 2));
  Serial.print("  ");

  int plotRpm = RPM / 100;
  Serial.println(plotRpm);

  // Use LEDs to indicate if feedback is above, below or at target
  indicator();
}


///////////////////////////////////////////////////////////////
// 14. SETPOINT MAPPING
///////////////////////////////////////////////////////////////

void mapSetpoint() {
  if (digitalRead(SPEEDPIN) == HIGH) {
    // 0-x = low speed mode
    setpoint_holder = fmap(setpoint_holder, 0, 1023, 0, maxSlowSetpoint);

    // Turn on low speed pin
    digitalWrite(LOWSPDPIN, HIGH);
  }
  else {
    // High speed mode
    setpoint_holder = fmap(setpoint_holder, 0, 1023, 0, maxFastSetpoint);

    // Turn off low speed pin
    digitalWrite(LOWSPDPIN, LOW);
  }
}


///////////////////////////////////////////////////////////////
// 15. ANALOG INPUT FILTERING
///////////////////////////////////////////////////////////////

void sampleAndFix() {

  // Averaging out samples to fix jitter
  double avgCount = 0;
  double feedbackAvg = 0;
  double setpointAvg = 0;

  last = currentMillis;

  // While there is time left in loopFreq, sample and average
  while (last - currentMillis <= loopFreq) {

    // Sample potentiometer for setpoint
    double SETAVG = analogRead(PIN_SETPOINT);
    setpointAvg += SETAVG;

    // Read tacho counts
    double fAvg = counter;
    feedbackAvg += fAvg;

    avgCount++;
    last = millis();

    // Low-pass filter
    double w = 0.7;
    feedback = feedback + w * (counter - feedback);

    if (testRunEnabled == 0) {
      setpoint_holder = setpointAvg / avgCount;
      mapSetpoint();
      setpoint = setpoint_holder;
    }
  }
}


///////////////////////////////////////////////////////////////
// 16. STARTUP BLINK
///////////////////////////////////////////////////////////////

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
////////////////////////////////////////////////////////
// 17. SETUP
////////////////////////////////////////////////////////

void setup() {

  Serial.begin(9600);

  // Interval at which PID calculations are allowed to run in milliseconds
  myPID.setTimeStep(loopFreq);

  // Analog pot. f. setpoint
  pinMode(PIN_SETPOINT, INPUT);

  // Zero cross detect
  pinMode(DETECT, INPUT);

  // Enable pull-up resistor
  digitalWrite(DETECT, HIGH);

  // TachoDetect
  pinMode(TACHO, INPUT);

  // Enable pull-up resistor
  digitalWrite(TACHO, HIGH);

  // TRIAC gate control
  pinMode(GATE, OUTPUT);

  // POWERRELAY pin
  pinMode(POWERRELAY, OUTPUT);

  // Initially set to LOW = off
  digitalWrite(POWERRELAY, LOW);

  // POWERRELAY = off if low speed is selected and vice versa
  pinMode(SPEEDPIN, INPUT);

  // Indicator pins
  pinMode(SP_LOW, OUTPUT);
  pinMode(SP_HIT, OUTPUT);
  pinMode(SP_HIGH, OUTPUT);

  // PID gain potmeter pins
  pinMode(P_GAINPIN, INPUT);
  pinMode(I_GAINPIN, INPUT);
  pinMode(D_GAINPIN, INPUT);
  pinMode(TESTPIN, INPUT);

  // 10k resistor from external 5V source to AREF pin
  analogReference(EXTERNAL);

  // Initialize the comparator
  OCR1A = 100;

  // Enable comparator A and overflow interrupts
  TIMSK1 = 0x03;

  // Timer control registers set for normal operation, timer disabled
  TCCR1A = 0x00;
  TCCR1B = 0x00;

  // IRQ0 is pin 2 — call zeroCrossingInterrupt on rising signal
  attachInterrupt(digitalPinToInterrupt(2), zeroCrossingInterrupt, RISING);

  // IRQ1 is pin 3 — call tachoInterrupt on rising signal
  attachInterrupt(digitalPinToInterrupt(3), tachoInterrupt, RISING);

  delay(5);

  // Hold momentary button during startup to initiate test run
  if (digitalRead(TESTPIN) == LOW) {
    testRunEnabled = 1;
  }

  // Debug and test sequence
  if (testRunEnabled == 1) {
    // setpoint = 20; //debug and test sequence
    digitalWrite(POWERRELAY, HIGH);
  }

  // Reset counter & output before start
  counter = 0;
  output = 0;

  startupBlink();
}


////////////////////////////////////////////////////////
// 18. MAIN LOOP
////////////////////////////////////////////////////////

void loop() {

  currentMillis = millis();

  // If feedback minus prevFeedback is less than -10, and it has been less than 50 (interval3)
  // and SP = 0, switch off relay.
  if (feedback - prevFeedback < -10 &&
      currentMillis - previousMillis1 >= interval3 &&
      serialOutPause == 0) {

    previousMillis1 = millis();
    digitalWrite(POWERRELAY, LOW);
  }

  // Equation for max and min integral (eq. for a line)
  double maxIntegral = setpoint * 0.4 + 40;
  double minIntegral = setpoint * 0.2 + 40;

  // Cut off power if setpoint is below relayOff
  // Reset PID
  if (setpoint <= relayOff && serialOutPause == 0) {

    detachInterrupt(digitalPinToInterrupt(2));
    output = 0;
    myPID.reset();

    digitalWrite(POWERRELAY, LOW);
    digitalWrite(GATE, LOW);

    soft = minPower;
    softFlag = 1;
    serialOutPause = 1;

    // Delay before allowing triac to fire
    delay(500);
  }

  // If previous state was idle, delay triac output when switching POWERRELAY
  if (setpoint > relayOff && serialOutPause == 1) {

    digitalWrite(POWERRELAY, HIGH);
    delay(150);

    attachInterrupt(digitalPinToInterrupt(2), zeroCrossingInterrupt, RISING);
    delay(1);

    serialOutPause = 0;
    myPID.setIntegral(maxIntegral);
  }

  // PID run
  if (serialOutPause != 1) {
    myPID.run();

    // Invert output
    output = map(output, maxPower, minPower, minPower, maxPower);
  }


  /////////////////////////////////////////////////////////////////
  // Soft-Start®
  /////////////////////////////////////////////////////////////////

  // If output is less (=higher power output) than soft, decrease soft
  if (softFlag == 1 && output <= soft && serialOutPause != 1) {
    soft = soft - 5;
    output = soft;
  }

  // Disable soft-start when PID output exceeds soft
  else if (soft < output && softFlag != 0 && serialOutPause != 1) {
    softFlag = 0;
  }


  /////////////////////////////////////////////////////////////////
  // Power output
  /////////////////////////////////////////////////////////////////

  // Fire timed triac shot
  if (coast == 0) {
    OCR1A = output;
  }
  else {
    // If coasting, cut power output
    output = 0;
    OCR1A = output;
    coast = 0;
  }


  /////////////////////////////////////////////////////////////////
  // Fine tuning
  /////////////////////////////////////////////////////////////////

  int fineAdjust = 5;

  // Limit max integral summation
  if (myPID.getIntegral() > maxIntegral) {
    myPID.setIntegral(maxIntegral);
  }

  // If feedback is +/- X of setpoint, adjust gains for finer control
  if (myPID.atSetPoint(fineAdjust) == 1 && serialOutPause == 0) {

    myPID.setGains(
      pGain * Kp * 0.5,
      iGain * Ki * 1.2,
      dGain * Kd * 4
    );
  }

  else {

    // Actuator saturation: catch coasting undershoot
    if (output <= minPower &&
        feedback > setpoint + fineAdjust &&
        serialOutPause == 0) {

      myPID.setGains(
        pGain * Kp * 1,
        iGain * Ki * 2,
        dGain * Kd * 0.5
      );

      myPID.setIntegral(maxIntegral);
      coast = 1;
    }

    // Actuator saturation: catch overshoot at acceleration
    if (output == maxPower &&
        feedback < setpoint - fineAdjust &&
        serialOutPause == 0) {

      myPID.setGains(
        pGain * Kp * 1.3,
        iGain * Ki,
        dGain * Kd * 2
      );

      myPID.setIntegral(maxIntegral);
    }

    // Standard gains
    if (abs(feedback - setpoint) > fineAdjust &&
        output <= minPower &&
        output != maxPower &&
        serialOutPause == 0) {

      myPID.setGains(
        pGain * Kp,
        iGain * Ki * 1.4,
        dGain * Kd
      );
    }
  }


  /////////////////////////////////////////////////////////////////
  // Test sequence
  /////////////////////////////////////////////////////////////////

  if (testRunEnabled == 1) {

    int minSet = 20;
    int maxSet = 60;

    if (millis() - last2 >= interval2) {

      last2 = millis();

      // If not decreasing and close to setpoint, increase setpoint
      if (decrease == 0 &&
          setpoint < maxSet &&
          myPID.atSetPoint(fineAdjust) == 1) {

        if (millis() - hold >= 3000) {
          hold = millis();
          setpoint = setpoint + 20;
        }
      }

      // Otherwise enter decrease mode
      else {
        decrease = 1;
        interval2 = 7000;
      }

      // Decrease mode
      if (decrease == 1 &&
          setpoint > minSet &&
          myPID.atSetPoint(fineAdjust) == 1) {

        if (millis() - hold >= 3000) {
          hold = millis();
          setpoint = setpoint - 10;
        }
      }

      else {
        decrease = 0;
        interval2 = 5000;
      }
    }
  }


  /////////////////////////////////////////////////////////////////
  // RPM update
  /////////////////////////////////////////////////////////////////

  rpm();


  /////////////////////////////////////////////////////////////////
  // Run / Plot section
  /////////////////////////////////////////////////////////////////

  if (currentMillis - previousMillis >= interval &&
      serialOutPause == 0) {

    previousMillis = millis();

    rpmcalc();
    sampleGainPins();
    plot();

    myPID.setGains(
      pGain * Kp,
      iGain * Ki,
      dGain * Kd
    );
  }


  /////////////////////////////////////////////////////////////////
  // Idle / Plot section
  /////////////////////////////////////////////////////////////////

  if (currentMillis - previousMillis >= intervalSerial &&
      serialOutPause == 1) {

    previousMillis = millis();

    sampleGainPins();
    rpmcalc();
    plot();
  }


  /////////////////////////////////////////////////////////////////
  // Sample potentiometers
  /////////////////////////////////////////////////////////////////

  sampleAndFix();
}
