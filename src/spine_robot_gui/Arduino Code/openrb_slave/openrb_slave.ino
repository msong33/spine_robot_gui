// ============================================================
// OpenRB-150 - Screw (Dynamixel) Controller
// Slave to Arduino Mega via hardware sync/done pins.
//
// Pin connections to Arduino Mega:
//   SYNC_PIN (pin 3) <- Mega pin 53 (syncPin)
//   DONE_PIN (pin 5) -> Mega pin 52 (donePin)
//
// Signaling protocol:
//   SYNC_PIN idles LOW. The Mega sends a HIGH pulse to command one move.
//   The pulse width encodes BOTH direction and angle:
//     extend  (CW):  width = PULSE_EXTEND_BASE_MS   + degrees  (201..560 ms)
//     contract(CCW): width = PULSE_CONTRACT_BASE_MS + degrees  (701..1060 ms)
//   A full screw step is degrees = MOVE_DEGREES (360). A trailing partial
//   drive cycle sends fewer degrees so the screw stops on a fraction of a
//   step. width < PULSE_SPLIT_MS is the extend band, else contract; the base
//   for that band is subtracted back off to recover the angle.
//
//   The move begins on the falling edge, once the width is known.
//   Each command moves relative to current position, so the same
//   command can be repeated any number of times in a row.
//
//   After move completes, OpenRB pulses DONE_PIN HIGH briefly
//   to notify the Mega.
// ============================================================

#include <Dynamixel2Arduino.h>

#define DXL_SERIAL   Serial1
#define DEBUG_SERIAL Serial

const int DXL_DIR_PIN = -1;  // Not used on OpenRB-150
const int SYNC_PIN    = 3;   // Input: signal from Arduino Mega
const int DONE_PIN    = 5;   // Output: pulse HIGH when move complete

const float TOLERANCE        = 2.0;     // Degrees within which target is reached
const float MOVE_DEGREES     = 360.0;   // Degrees in one full screw step

const float MY_CURRENT_LIMIT = 760.0;   // mA, compared as magnitude

const unsigned long MOVE_TIMEOUT_MS = 5000;  // A 360deg move takes ~800ms

// Sync pulse decoding. The Mega sends a HIGH pulse whose width is:
//   extend:   PULSE_EXTEND_BASE_MS   + degrees   (201..560 ms for 1..360)
//   contract: PULSE_CONTRACT_BASE_MS + degrees   (701..1060 ms for 1..360)
// The bands do not overlap; PULSE_SPLIT_MS sits in the gap between them.
const unsigned long PULSE_EXTEND_BASE_MS   = 200;
const unsigned long PULSE_CONTRACT_BASE_MS = 700;
const unsigned long PULSE_SPLIT_MS         = 630;   // Below = extend band, at/above = contract band
const unsigned long PULSE_MAX_MS           = 1500;  // Longer than any real command = stuck line, ignore

const unsigned long SERIAL_WAIT_MS = 3000;  // Max wait for a USB serial monitor

const uint8_t DXL_ID               = 1;
const float   DXL_PROTOCOL_VERSION = 2.0;

Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);
using namespace ControlTableItem;


// ---- Setup ----

void setup() {
  // Pulldown so the idle level is a defined LOW even if the sync wire is
  // loose — a floating input would drift and fire phantom moves.
  pinMode(SYNC_PIN, INPUT_PULLDOWN);
  pinMode(DONE_PIN, OUTPUT);
  digitalWrite(DONE_PIN, LOW);

  DEBUG_SERIAL.begin(115200);
  // Wait briefly for a USB serial monitor, but NEVER block on it. Running
  // untethered is the normal case, and blocking here means setup() never
  // finishes, loop() never runs, and every Mega screw command times out.
  unsigned long serialWait = millis();
  while (!DEBUG_SERIAL && millis() - serialWait < SERIAL_WAIT_MS);

  dxl.begin(57600);
  dxl.setPortProtocolVersion(DXL_PROTOCOL_VERSION);
  dxl.ping(DXL_ID);
  dxl.torqueOff(DXL_ID);

  // Use extended position mode so the motor can rotate past 360deg
  dxl.setOperatingMode(DXL_ID, OP_EXTENDED_POSITION);
  dxl.torqueOn(DXL_ID);
  dxl.writeControlTableItem(PROFILE_VELOCITY, DXL_ID, 800);

  DEBUG_SERIAL.println("OpenRB ready — waiting for sync pulse...");
}


// ---- Move Dynamixel relative to current position ----
// degrees > 0: CW (extend)
// degrees < 0: CCW (contract)

void moveRelative(float degrees) {
  dxl.torqueOn(DXL_ID);

  // Read current position and compute target
  float currentPos = dxl.getPresentPosition(DXL_ID, UNIT_DEGREE);
  float targetPos  = currentPos + degrees;

  DEBUG_SERIAL.print("Current: ");
  DEBUG_SERIAL.print(currentPos);
  DEBUG_SERIAL.print("deg -> Target: ");
  DEBUG_SERIAL.print(targetPos);
  DEBUG_SERIAL.println("deg");

  dxl.setGoalPosition(DXL_ID, targetPos, UNIT_DEGREE);

  unsigned long start = millis();
  while (true) {
    float pos     = dxl.getPresentPosition(DXL_ID, UNIT_DEGREE);
    float current = dxl.getPresentCurrent(DXL_ID, UNIT_MILLI_AMPERE);

    if (abs(pos - targetPos) <= TOLERANCE) {
      DEBUG_SERIAL.println("Reached target");
      break;
    }
    // Present current is SIGNED — negative while contracting — so this must
    // compare magnitude. A bare `current > limit` never trips on contract.
    if (abs(current) > MY_CURRENT_LIMIT) {
      DEBUG_SERIAL.print("Current limit exceeded (");
      DEBUG_SERIAL.print(current);
      DEBUG_SERIAL.println("mA) — stopping");
      break;
    }
    // Bounded so a move that neither arrives nor overcurrents cannot wedge
    // the board in this loop forever, needing a power cycle to recover.
    if (millis() - start > MOVE_TIMEOUT_MS) {
      DEBUG_SERIAL.print("Move timed out at ");
      DEBUG_SERIAL.print(pos);
      DEBUG_SERIAL.println("deg — stopping");
      break;
    }
    delay(50);
  }

  dxl.torqueOff(DXL_ID);

  // Pulse DONE_PIN to notify Mega
  digitalWrite(DONE_PIN, HIGH);
  delay(100);
  digitalWrite(DONE_PIN, LOW);
  DEBUG_SERIAL.println("Done signal sent to Mega.");
}


// ---- Main loop ----
//
// SYNC_PIN idles LOW. A HIGH pulse commands one move; its width carries both
// the direction and the angle:
//   width < PULSE_SPLIT_MS  -> extend   (CW),  degrees = width - PULSE_EXTEND_BASE_MS
//   width >= PULSE_SPLIT_MS -> contract (CCW), degrees = width - PULSE_CONTRACT_BASE_MS
// degrees is clamped to 1..MOVE_DEGREES to absorb noise and timing slop.
//
// The move starts on the falling edge, once the full width is known.
// Measuring width instead of reading a resting level means the line is
// never ambiguous: a pin sitting at idle can't be mistaken for a command.

void loop() {
  if (digitalRead(SYNC_PIN) == LOW) {
    // Heartbeat so a silent board is distinguishable from a stuck one:
    // if these stop, loop() is blocked; if they never start, setup() is.
    static unsigned long lastBeat = 0;
    if (millis() - lastBeat > 5000) {
      lastBeat = millis();
      DEBUG_SERIAL.println("idle (sync LOW)");
    }
    delay(5);
    return;
  }

  // Rising edge — time how long the line stays HIGH.
  // Nothing is printed inside this loop to keep the measurement tight.
  unsigned long start = millis();
  while (digitalRead(SYNC_PIN) == HIGH) {
    if (millis() - start > PULSE_MAX_MS) {
      DEBUG_SERIAL.println("Sync line stuck HIGH - ignoring");
      while (digitalRead(SYNC_PIN) == HIGH);  // Wait it out, no move
      return;
    }
  }
  unsigned long width = millis() - start;

  // Recover direction and angle from the pulse width.
  int   dir;
  float degrees;
  if (width < PULSE_SPLIT_MS) {
    dir     = 1;   // extend, CW
    degrees = (float)((long)width - (long)PULSE_EXTEND_BASE_MS);
  } else {
    dir     = -1;  // contract, CCW
    degrees = (float)((long)width - (long)PULSE_CONTRACT_BASE_MS);
  }
  if (degrees < 1.0)          degrees = 1.0;
  if (degrees > MOVE_DEGREES) degrees = MOVE_DEGREES;

  DEBUG_SERIAL.print(width);
  DEBUG_SERIAL.print("ms pulse -> ");
  DEBUG_SERIAL.print(dir > 0 ? "Extending +" : "Contracting -");
  DEBUG_SERIAL.print(degrees);
  DEBUG_SERIAL.println(dir > 0 ? "deg CW" : "deg CCW");
  moveRelative(dir * degrees);
}
