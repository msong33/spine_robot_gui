// ============================================================
// Arduino Mega - Main Controller
// Controls: Clamp motors (A & B via TB6612)
// Coordinates with OpenRB-150 via syncPin/donePin for screw
// Communicates with Python GUI via Serial (115200 baud)
//
// Serial command protocol from GUI:
//   1\n  -> Tighten top clamp  (motor 1 CCW until it grips)
//   2\n  -> Release top clamp  (motor 1 CW  270deg)
//   3\n  -> Tighten bottom clamp (motor 2 CCW until it grips)
//   4\n  -> Release bottom clamp (motor 2 CW  270deg)
//   5\n  -> Contract screw (signal OpenRB: long HIGH pulse)
//   6\n  -> Extend screw   (signal OpenRB: short HIGH pulse)
//   7\n  -> Release all clamps (turn1 + turn2)
//   8,<cycles>,<speed>,<finalDeg>\n -> Forward needle drive
//   9,<cycles>,<speed>,<finalDeg>\n -> Backward needle drive
//   10\n -> Diagnostic: hold syncPin HIGH 4s to test the wire to OpenRB
//   S    -> Stop current task
//
//   Each drive cycle turns the screw screwTurnsPerCycle (2) full turns per
//   extend and per contract: 720deg = 2/12 inch = ~4.233 mm of needle travel.
//   <finalDeg> (0-719) is the screw rotation for one trailing partial
//   cycle, so a drive can stop on a fraction of a cycle. 0 = none.
//
// Serial responses to GUI:
//   "true"       -> task started/running
//   "false"      -> task finished or stopped
//   "CYCLE:X,Y"  -> cycle progress update
//
// OpenRB signaling:
//   syncPin idles LOW. A HIGH pulse commands one screw move. The pulse
//   width encodes BOTH the direction and the angle:
//   - Extend:   width = syncPulseExtendBaseMs   + degrees  (ms)
//   - Contract: width = syncPulseContractBaseMs + degrees  (ms)
//   A full step is degrees = MOVE_DEGREES (360). The OpenRB subtracts the
//   matching base to recover the angle. Because the line always returns to
//   LOW, every command produces a fresh rising edge and repeating one
//   direction works any number of times. The pulse is released before
//   waiting for donePin, since the OpenRB only starts moving once the line
//   falls back LOW.
// ============================================================

#define STBY1 13
#define AIN1  12
#define AIN2  11
#define BIN1  10
#define BIN2   9
#define STBY2  8

#define encoder1A  3
#define encoder1B  2
#define encoder2A 18
#define encoder2B 19

const int syncPin = 53;  // Output to OpenRB SYNC_PIN
const int donePin = 52;  // Input from OpenRB DONE_PIN

// Sync pulse width encodes direction + angle: the OpenRB times the HIGH
// pulse and subtracts the matching base to recover the rotation in degrees.
// Extend band  = base + (1..360) -> 201..560 ms
// Contract band = base + (1..360) -> 701..1060 ms
// The two bands never overlap and both stay clear of the OpenRB's stuck-line
// cutoff (~1500 ms). A full screw step is screwFullTurnDeg.
const int           screwFullTurnDeg        = 360;

// Screw turns per extend/contract inside a forward/backward drive cycle.
// One OpenRB pulse can carry at most screwFullTurnDeg, so a cycle's move is
// sent as this many back-to-back pulses (see screwMove). The GUI's
// screw_turns_per_cycle in gui_node.py MUST match, or its mm math is wrong.
const int screwTurnsPerCycle = 2;
const int screwCycleDeg      = screwFullTurnDeg * screwTurnsPerCycle;  // 720
const unsigned long syncPulseExtendBaseMs   = 200;  // extend:   width = base + degrees
const unsigned long syncPulseContractBaseMs = 700;  // contract: width = base + degrees

// Clamp direction, as passed to turnClamp()'s cw argument (1 = CW, 2 = CCW).
// Flip these two values if a clamp ever tightens when it should release.
const int dirTighten = 2;  // CCW tightens the clamps
const int dirRelease = 1;  // CW  releases the clamps

// Clamp stall detection, used when tightening. A gripped clamp cannot turn
// further, so the encoder going quiet is how we know it is tight.
// Tune these if tightening stops short, or grinds after it has gripped:
//   stallMinCounts up / stallWindowMs down -> stops sooner, risks stopping early
//   stallMinCounts down / stallWindowMs up -> grips harder, grinds longer
const int           stallMinCounts = 2;    // Net counts that count as progress
const unsigned long stallWindowMs  = 150;  // No progress this long = gripped (or release stuck)
const unsigned long stallGraceMs   = 400;  // Ignore stalls while spinning up

// These two imply a MINIMUM usable speed: the encoder must manage
// stallMinCounts within stallWindowMs, i.e. about 13 counts/sec, or a healthy
// tighten looks gripped and stops immediately. For reference, speed 40 runs
// at roughly 52 counts/sec, so normal operation has ~4x margin. If you ever
// drive the clamps far slower than that, widen stallWindowMs to match.

// Fault guard for tightening: the encoder making no progress at all for
// this long means jammed, or the encoder is disconnected. Deliberately not an
// absolute time limit — a slow-but-healthy turn can legitimately take 30s+ at
// low speed, and an absolute cap would abort it. Only lack of motion faults.
const unsigned long noProgressFaultMs = 2000;

volatile int encoder1Pos = 0;
volatile int encoder2Pos = 0;
const int encoderCountsOneRev = 596;
const int counts270 = (int)(encoderCountsOneRev * 270.0 / 360.0);  // = 447 counts

// Runaway cap for tightening, which otherwise has no angle target at all.
// Only reached if the clamp never grips — a slipped coupling, a stripped
// thread, nothing in the jaws — so it is set far beyond any real grip.
const long tightenMaxCounts = (long)encoderCountsOneRev * 3;  // 3 revolutions

// After a tighten grips, back the motor off this far so the jaws hold without
// staying jammed (a jammed clamp is hard to release). 596 counts = 360deg, so
// 15 counts is about 9deg. Raise it if clamps still jam, lower it if they slip.
const int           tightenBackoffCounts = 15;
const unsigned long tightenBackoffMaxMs  = 500;  // Give up backing off after this

char GUIInput[24];
int parsedInputValues[4];
int pos = 0;

bool stopRequested   = false;
bool functionRunning = false;


// ---- Encoder ISRs ----

void doEncoder1() {
  encoder1Pos += (digitalRead(encoder1B) == digitalRead(encoder1A)) ? 1 : -1;
}

void doEncoder2() {
  encoder2Pos += (digitalRead(encoder2B) == digitalRead(encoder2A)) ? 1 : -1;
}


// ---- Setup ----

void setup() {
  Serial.begin(115200);

  pinMode(STBY1, OUTPUT);
  pinMode(AIN1,  OUTPUT);
  pinMode(AIN2,  OUTPUT);
  pinMode(BIN1,  OUTPUT);
  pinMode(BIN2,  OUTPUT);
  pinMode(STBY2, OUTPUT);

  pinMode(syncPin, OUTPUT);
  pinMode(donePin, INPUT);

  pinMode(encoder1A, INPUT);
  pinMode(encoder1B, INPUT);
  pinMode(encoder2A, INPUT);
  pinMode(encoder2B, INPUT);

  attachInterrupt(digitalPinToInterrupt(encoder1A), doEncoder1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encoder2A), doEncoder2, CHANGE);

  digitalWrite(STBY1, HIGH);
  digitalWrite(STBY2, HIGH);
  digitalWrite(syncPin, LOW);

  Serial.println("false");  // Tell GUI we are ready
}


// ---- Motor control ----

void move(int motor, int speed, int cw) {
  digitalWrite(STBY1, HIGH);
  if (motor == 1) {
    if (cw == 1) { digitalWrite(AIN1, LOW);  analogWrite(AIN2, 255 - speed); }
    else         { analogWrite(AIN1, speed); digitalWrite(AIN2, HIGH); }
  } else if (motor == 2) {
    if (cw == 1) { digitalWrite(BIN1, LOW);  analogWrite(BIN2, 255 - speed); }
    else         { analogWrite(BIN1, speed); digitalWrite(BIN2, HIGH); }
  }
}

void stopMotor(int motor) {
  if (motor == 1) { digitalWrite(AIN1, LOW); digitalWrite(AIN2, HIGH); }
  else if (motor == 2) { digitalWrite(BIN1, LOW); digitalWrite(BIN2, HIGH); }
}


// ---- Core movement: turn a clamp motor ----
// motor: 1 or 2
// cw:    1 = clockwise, 2 = counter-clockwise
//
// TIGHTENING runs until the clamp grips, however far that takes — a stalled
// encoder is the only normal way it finishes. There is no angle target,
// because how far a clamp must turn to be tight depends on the spine, so any
// fixed angle would either stop short of a grip or grind against one.
// tightenMaxCounts bounds only the case where it never grips at all.
//
// RELEASING runs a fixed 270deg: a clamp left partly closed would drag on the
// spine during the next drive step. It also stops if the motor stalls, since a
// release that cannot turn is jammed or driving the wrong way, and pushing on
// would only grind the clamp shut and cook the motor and TB6612.
//
// The choice comes from the direction rather than from the caller, so every
// tighten behaves this way — the Setup buttons and both tighten steps of each
// forward and backward drive cycle.
//
// Returns true if the move ended because the motor stopped moving.

bool turnClamp(int motor, int speed, int cw) {
  const bool stopOnStall = (cw == dirTighten);

  int initialPos = (motor == 1) ? encoder1Pos : encoder2Pos;
  int lastPos    = initialPos;

  unsigned long start        = millis();
  unsigned long lastProgress = start;
  bool stalled = false;
  bool gripped = false;  // Normal end of a tighten: triggers the back-off

  move(motor, speed, cw);

  while (true) {
    int  currentPos = (motor == 1) ? encoder1Pos : encoder2Pos;
    long travelled  = labs((long)currentPos - initialPos);

    // Releasing stops at its angle target. Tightening has none: it keeps
    // going until it grips, bounded only by the runaway cap below.
    if (!stopOnStall && travelled >= counts270) break;

    if (stopOnStall && travelled >= tightenMaxCounts) {
      Serial.print("Clamp motor ");
      Serial.print(motor);
      Serial.print(" turned ");
      Serial.print(travelled);
      Serial.println(" counts without gripping - stopping, check the clamp");
      stalled = true;
      break;
    }

    checkStopRequested();
    if (stopRequested) break;

    // Net displacement since the last checkpoint, not a count of encoder
    // edges, so jitter at a standstill cannot masquerade as progress.
    if (abs(currentPos - lastPos) >= stallMinCounts) {
      lastPos      = currentPos;
      lastProgress = millis();
    } else if (millis() - start > stallGraceMs) {
      unsigned long idleMs = millis() - lastProgress;

      // Tightening: the clamp has gripped. This is the normal stop, and the
      // count is reported bare because tightening has no target to be "of".
      if (stopOnStall && idleMs > stallWindowMs) {
        stalled = true;
        gripped = true;
        Serial.print("Clamp gripped: motor ");
        Serial.print(motor);
        Serial.print(" stalled after ");
        Serial.print(travelled);
        Serial.println(" counts");
        break;
      }

      // Releasing: a stall is never normal. Stop instead of grinding until
      // Stop is pressed, and say so. If this fires every time, check that
      // dirRelease really opens this clamp.
      if (!stopOnStall && idleMs > stallWindowMs) {
        stalled = true;
        Serial.print("Release stalled: motor ");
        Serial.print(motor);
        Serial.print(" stuck after ");
        Serial.print(travelled);
        Serial.print(" of ");
        Serial.print(counts270);
        Serial.println(" counts - check clamp direction");
        break;
      }

      // No motion at all for far longer than a grip would take. Jammed, or
      // the encoder is not reporting. A fault, not a grip.
      if (idleMs > noProgressFaultMs) {
        stalled = true;
        Serial.print("Motor ");
        Serial.print(motor);
        Serial.print(" not moving after ");
        Serial.print(travelled);
        Serial.println(" counts - jammed or encoder disconnected");
        break;
      }
    }

    move(motor, speed, cw);
  }

  stopMotor(motor);

  // Ease off a gripped clamp so it holds without jamming.
  if (gripped && tightenBackoffCounts > 0) {
    delay(30);
    int  backStart = (motor == 1) ? encoder1Pos : encoder2Pos;
    unsigned long t0 = millis();
    move(motor, speed, dirRelease);
    while (millis() - t0 < tightenBackoffMaxMs) {
      int now = (motor == 1) ? encoder1Pos : encoder2Pos;
      if (abs(now - backStart) >= tightenBackoffCounts) break;
    }
    stopMotor(motor);
  }

  return stalled;
}


// ---- Named clamp/turn wrappers ----

void clamp1(int speed) {
  // Tighten top clamp: motor 1 CCW 270deg
  Serial.println("true");
  turnClamp(1, speed, dirTighten);
  if (!functionRunning) { stopRequested = false; Serial.println("false"); }
}

void turn1(int speed) {
  // Release top clamp: motor 1 CW 270deg
  Serial.println("true");
  turnClamp(1, speed, dirRelease);
  if (!functionRunning) { stopRequested = false; Serial.println("false"); }
}

void clamp2(int speed) {
  // Tighten bottom clamp: motor 2 CCW 270deg
  Serial.println("true");
  turnClamp(2, speed, dirTighten);
  if (!functionRunning) { stopRequested = false; Serial.println("false"); }
}

void turn2(int speed) {
  // Release bottom clamp: motor 2 CW 270deg
  Serial.println("true");
  turnClamp(2, speed, dirRelease);
  if (!functionRunning) { stopRequested = false; Serial.println("false"); }
}

// Release all clamps: turn1 then turn2 sequentially
void turn12(int speed) {
  functionRunning = true;
  Serial.println("true");
  checkStopRequested();
  if (!stopRequested) turn1(speed);
  checkStopRequested();
  if (!stopRequested) turn2(speed);
  stopRequested = false;
  Serial.println("false");
  functionRunning = false;
}


// ---- OpenRB coordination ----

// Wait for donePin to pulse HIGH then return LOW.
// Returns true on success, false if stopped or timed out.
bool waitForDone() {
  unsigned long start = millis();
  // Wait for donePin to go HIGH
  while (digitalRead(donePin) == LOW) {
    checkStopRequested();
    if (stopRequested) return false;
    if (millis() - start > 15000) {
      Serial.println("OpenRB timeout");
      return false;
    }
  }
  // Wait for donePin to return LOW (end of pulse)
  while (digitalRead(donePin) == HIGH);
  delay(50);  // Short settle time
  return true;
}

// Signal OpenRB with a HIGH pulse whose width selects direction AND angle.
// syncPin idles LOW at all times, so repeated commands each produce a fresh
// rising edge and are never ambiguous.
//
//   extend = true  -> width = syncPulseExtendBaseMs   + degrees -> CW
//   extend = false -> width = syncPulseContractBaseMs + degrees -> CCW
//
// degrees is clamped to 1..screwFullTurnDeg. A normal step passes
// screwFullTurnDeg; a trailing partial cycle passes less.
//
// The pulse is released BEFORE waiting for done: the OpenRB classifies the
// pulse only once syncPin falls back LOW, so holding the line here would
// deadlock both sides against each other.
//
// Returns true only if the OpenRB confirmed the move. Callers in a
// composite drive MUST abort on false: continuing would clamp against a
// screw that never moved.

bool triggerOpenRB(bool extend, int degrees) {
  Serial.println("true");

  if (degrees < 1) degrees = 1;
  if (degrees > screwFullTurnDeg) degrees = screwFullTurnDeg;
  unsigned long width =
      (extend ? syncPulseExtendBaseMs : syncPulseContractBaseMs) + (unsigned long)degrees;

  digitalWrite(syncPin, HIGH);
  delay(width);
  digitalWrite(syncPin, LOW);

  bool ok = waitForDone();

  if (!functionRunning) {
    stopRequested = false;
    Serial.println("false");
  }
  return ok;
}


// Diagnostic: hold syncPin HIGH for longer than the OpenRB's PULSE_MAX_MS
// (~1.5s), so a correctly wired OpenRB is forced to log "Sync line stuck HIGH".
// This proves the sync wire end to end without moving the screw. Also
// reports the idle level of donePin, which catches a swapped sync/done pair.
void syncLineTest() {
  Serial.print("donePin idle reads ");
  Serial.println(digitalRead(donePin) == HIGH
                 ? "HIGH - unexpected, suspect swapped or shorted wiring"
                 : "LOW - as expected");

  Serial.println("Holding syncPin HIGH 4000ms - watch the OpenRB monitor");
  digitalWrite(syncPin, HIGH);
  delay(4000);
  digitalWrite(syncPin, LOW);

  Serial.println("syncPin released LOW.");
  Serial.println("  OpenRB logged 'stuck HIGH'  -> sync wire is good");
  Serial.println("  OpenRB logged nothing       -> sync wire or pin 3 is dead");
  Serial.println("false");
}


// ---- Composite drive functions ----
//
// Each screw turn is 1/12 inch of needle travel, ~2.117 mm, and a full cycle
// turns the screw screwCycleDeg (screwTurnsPerCycle turns, ~4.233 mm). A
// drive runs `cycles` full cycles; if finalDeg > 0 (1..screwCycleDeg-1) it
// then runs one more cycle with both screw moves scaled to finalDeg, so the
// drive can finish on a fraction of a step (drive-by-total-insertion in the
// GUI).

// Turn the screw `degrees` in one direction, as consecutive OpenRB moves of
// at most screwFullTurnDeg each. Returns false if any move fails or Stop.
bool screwMove(bool extend, int degrees) {
  while (degrees > 0) {
    int step = degrees > screwFullTurnDeg ? screwFullTurnDeg : degrees;
    checkStopRequested(); if (stopRequested) return false;
    if (!triggerOpenRB(extend, step)) return false;
    degrees -= step;
  }
  return true;
}

// One forward cycle: extend -> tighten top -> release bottom ->
//                     contract -> tighten bottom -> release top
// Returns false if stopped mid-cycle or the OpenRB failed to confirm a move.
bool forwardCycle(int speed, int screwDeg) {
  checkStopRequested(); if (stopRequested) return false;
  if (!screwMove(true, screwDeg)) return false;
  delay(200);

  checkStopRequested(); if (stopRequested) return false;
  turnClamp(1, speed, dirTighten);
  delay(200);

  checkStopRequested(); if (stopRequested) return false;
  turnClamp(2, speed, dirRelease);
  delay(200);

  checkStopRequested(); if (stopRequested) return false;
  if (!screwMove(false, screwDeg)) return false;
  delay(200);

  checkStopRequested(); if (stopRequested) return false;
  turnClamp(2, speed, dirTighten);
  delay(200);

  checkStopRequested(); if (stopRequested) return false;
  turnClamp(1, speed, dirRelease);
  delay(200);

  return true;
}

// One backward cycle: contract -> tighten top -> release bottom ->
//                      extend -> tighten bottom -> release top
bool backwardCycle(int speed, int screwDeg) {
  checkStopRequested(); if (stopRequested) return false;
  if (!screwMove(false, screwDeg)) return false;
  delay(200);

  checkStopRequested(); if (stopRequested) return false;
  turnClamp(1, speed, dirTighten);
  delay(500);

  checkStopRequested(); if (stopRequested) return false;
  turnClamp(2, speed, dirRelease);
  delay(500);

  checkStopRequested(); if (stopRequested) return false;
  if (!screwMove(true, screwDeg)) return false;
  delay(200);

  checkStopRequested(); if (stopRequested) return false;
  turnClamp(2, speed, dirTighten);
  delay(500);

  checkStopRequested(); if (stopRequested) return false;
  turnClamp(1, speed, dirRelease);
  delay(500);

  return true;
}

void runDrive(bool forward, int cycles, int speed, int finalDeg) {
  functionRunning = true;
  Serial.println("true");

  if (finalDeg >= screwCycleDeg) finalDeg = screwCycleDeg - 1;
  int total = cycles + (finalDeg > 0 ? 1 : 0);
  bool aborted = false;

  for (int i = 0; i < cycles; i++) {
    aborted = !(forward ? forwardCycle(speed, screwCycleDeg)
                        : backwardCycle(speed, screwCycleDeg));
    if (aborted) break;
    Serial.print("CYCLE:");
    Serial.print(i + 1);
    Serial.print(",");
    Serial.println(total);
  }

  // Trailing partial cycle: both screw moves scaled down to finalDeg.
  if (!aborted && !stopRequested && finalDeg > 0) {
    if (forward ? forwardCycle(speed, finalDeg) : backwardCycle(speed, finalDeg)) {
      Serial.print("CYCLE:");
      Serial.print(total);
      Serial.print(",");
      Serial.println(total);
    }
  }

  stopRequested = false;
  Serial.println("false");
  functionRunning = false;
}

void forwardDrive(int cycles, int speed, int finalDeg)  { runDrive(true,  cycles, speed, finalDeg); }
void backwardDrive(int cycles, int speed, int finalDeg) { runDrive(false, cycles, speed, finalDeg); }


// ---- Serial helpers ----

void checkStopRequested() {
  while (Serial.available()) {
    char b = Serial.read();
    if (b == 'S') stopRequested = true;
  }
}


// ---- Main loop ----

void loop() {
  stopMotor(1);
  stopMotor(2);

  while (Serial.available()) {
    char commandByte = Serial.read();

    if (commandByte == '\n') {
      GUIInput[pos] = '\0';

      // Clear stale fields so a short command can't inherit a prior arg.
      for (int k = 0; k < 4; k++) parsedInputValues[k] = 0;

      char* token = strtok(GUIInput, ",");
      int i = 0;
      while (token != NULL && i < 4) {
        parsedInputValues[i++] = atoi(token);
        token = strtok(NULL, ",");
      }

      switch (parsedInputValues[0]) {
        case 1: clamp1(150);                                                break;  // Tighten top clamp
        case 2: turn1(200);                                                 break;  // Release top clamp
        case 3: clamp2(150);                                                break;  // Tighten bottom clamp
        case 4: turn2(200);                                                 break;  // Release bottom clamp
        case 5: triggerOpenRB(false, screwFullTurnDeg);                     break;  // Contract screw
        case 6: triggerOpenRB(true, screwFullTurnDeg);                      break;  // Extend screw
        case 7: turn12(200);                                                break;  // Release all clamps
        case 8: forwardDrive(parsedInputValues[1], parsedInputValues[2], parsedInputValues[3]);   break;  // Forward drive
        case 9: backwardDrive(parsedInputValues[1], parsedInputValues[2], parsedInputValues[3]);  break;  // Backward drive
        case 10: syncLineTest();                                            break;  // Sync wire diagnostic
      }

      pos = 0;

    } else {
      if (pos < sizeof(GUIInput) - 1) GUIInput[pos++] = commandByte;
      else pos = 0;
    }
  }
}
