/**
 * uStepper S32 torque-control rig firmware (development/validation tool).
 *
 * One sketch for both boards. Motor initialization is deferred to the serial
 * "I" command so that a host can initialize and calibrate one board at a time
 * while the other board is freewheeled/unpowered.
 *
 * Serial 115200 baud, newline-terminated commands. See help().
 */
#include <UstepperS32.h>

UstepperS32 stepper;
static char lineBuf[260];
static uint8_t lineLen = 0;
static bool initialized = false;

// Streaming
static uint32_t streamHz = 0;
static uint32_t streamLast = 0;
static char streamOut[160];

// Sine sweep generator (immediate reference, position mode)
static bool sweepActive = false;
static float sweepBase = 0.0f;
static float sweepAmp = 0.0f;
static float sweepPeriodMs = 1000.0f;
static uint32_t sweepCycles = 1;
static uint32_t sweepStartMs = 0;
static uint32_t sweepNextMs = 0;

static void printHelp()
{
  Serial.println(F("I init(TORQUE) | f freewheel | e enable outputs | s status"));
  Serial.println(F("p<deg> pos | t<pct> torque | l<pct> compliance | m<pct> limit | g<1..5> response"));
  Serial.println(F("y<deg> yield band | k<kp>,<kd>,<ki> gains | v<vel>,<acc> limits | z zero pos"));
  Serial.println(F("o<0|1> detent comp | w<scale> comp scale | C clear table | Y<0|1> table valid"));
  Serial.println(F("T<start>,<v0>,...,<v15> load detent entries (0.01% units)"));
  Serial.println(F("B<ampDeg>,<periodMs>,<cycles> sine sweep | X stop sweep | q<hz> stream | h help"));
}

static void printStatus()
{
  uint32_t raw = stepper.torque.getRawAbsolute();
  Serial.print(F("ST ready=")); Serial.print(stepper.isTorqueReady() ? 1 : 0);
  Serial.print(F(" fault=")); Serial.print(stepper.getTorqueFault());
  Serial.print(F(" out=")); Serial.print(stepper.torque.isOutputsEnabled() ? 1 : 0);
  Serial.print(F(" pos=")); Serial.print(stepper.getPositionDeg(), 4);
  Serial.print(F(" err=")); Serial.print(stepper.torque.getTargetErrorDeg(), 4);
  Serial.print(F(" vel=")); Serial.print(stepper.torque.getVelocityDegPerSec(), 2);
  Serial.print(F(" net=")); Serial.print(stepper.getTorque(), 3);
  Serial.print(F(" act=")); Serial.print(stepper.torque.getActuatorTorquePercent(), 3);
  Serial.print(F(" comp=")); Serial.print(stepper.torque.getCompTorquePercent(), 3);
  Serial.print(F(" raw=")); Serial.print(raw);
  Serial.print(F(" elec=")); Serial.print(stepper.torque.getElectricalAngleDeg(), 2);
  Serial.print(F(" sat=")); Serial.print(stepper.isCurrentSaturated() ? 1 : 0);
  Serial.print(F(" yEff=")); Serial.print(stepper.getEffectiveYieldBandDeg(), 2);
  Serial.print(F(" ovr=")); Serial.print(stepper.getLoopOverrunCount());
  Serial.print(F(" loop=")); Serial.print(stepper.getLoopTimeUs());
  Serial.print(F(" maxloop=")); Serial.print(stepper.torque.getMaxLoopTimeUs());
  Serial.print(F(" compValid=")); Serial.print(stepper.torque.isCoggingReady() ? 1 : 0);
  Serial.print(F(" compEn=")); Serial.print(stepper.torque.isCoggingCompEnabled() ? 1 : 0);
  Serial.print(F(" sat=")); Serial.print(stepper.torque.isCompSaturated() ? 1 : 0);
  Serial.print(F(" yield=")); Serial.print(stepper.torque.getYieldBandDeg(), 3);
  Serial.print(F(" irun=")); Serial.print(stepper.torque.getIRUN());
  Serial.println();
}

static void streamLine()
{
  uint32_t nowMs = millis();
  long posM = lroundf(stepper.getPositionDeg() * 1000.0f);
  long velC = lroundf(stepper.torque.getVelocityDegPerSec() * 100.0f);
  long netC = lroundf(stepper.getTorque() * 100.0f);
  long actC = lroundf(stepper.torque.getActuatorTorquePercent() * 100.0f);
  long compC = lroundf(stepper.torque.getCompTorquePercent() * 100.0f);
  int n = snprintf(streamOut, sizeof(streamOut),
                   "D %lu %ld %ld %ld %ld %ld %u %lu %lu\n",
                   (unsigned long)nowMs,
                   posM, velC, netC, actC, compC,
                   (unsigned)stepper.torque.getRawAbsolute(),
                   (unsigned long)stepper.getLoopTimeUs(),
                   (unsigned long)stepper.torque.getMaxLoopTimeUs());
  if (n > 0)
    Serial.write((const uint8_t *)streamOut, (size_t)n);
}

static void handleSweep()
{
  if (!sweepActive)
    return;
  uint32_t now = millis();
  if ((int32_t)(now - sweepNextMs) < 0)
    return;
  sweepNextMs += 1;
  float elapsed = (float)(now - sweepStartMs);
  float total = sweepPeriodMs * (float)sweepCycles;
  if (elapsed >= total)
  {
    stepper.torque.setPositionImmediate(sweepBase);
    sweepActive = false;
    Serial.println(F("SWEEP DONE"));
    return;
  }
  float ang = 2.0f * 3.14159265358979323846f * (elapsed / sweepPeriodMs);
  float ref = sweepBase + sweepAmp * sinf(ang);
  stepper.torque.setPositionImmediate(ref);
}

static void handleLine(char *s)
{
  while (*s == ' ') s++;
  if (!*s) return;
  char c = *s++;
  switch (c)
  {
    case 'I':
      if (initialized)
      {
        Serial.println(F("ALREADY INIT"));
        break;
      }
      stepper.setup(TORQUE, 200);
      if (!stepper.isTorqueReady())
      {
        Serial.print(F("INIT FAIL fault=")); Serial.println(stepper.getTorqueFault());
        break;
      }
      initialized = true;
      stepper.setMotorParameters(0.42f, 1.7f, 200);
      stepper.setResponse(3);
      stepper.setTorqueLimit(100.0f);
      stepper.setComplianceTorque(40.0f);
      stepper.setTorqueYieldBand(2.0f);
      stepper.torque.clearDetentTable();
      stepper.setCoggingComp(false);
      stepper.zeroPosition();
      Serial.print(F("INIT OK loop=")); Serial.print(stepper.getLoopTimeUs());
      Serial.print(F(" yield=")); Serial.println(stepper.torque.getYieldBandDeg(), 3);
      break;
    case 'f':
      sweepActive = false;
      stepper.torque.freewheel();
      Serial.println(F("FREEWHEEL"));
      break;
    case 'e':
      stepper.torque.enableOutputs();
      Serial.println(F("OUTPUTS ON"));
      break;
    case 's':
      printStatus();
      break;
    case 'p':
      sweepActive = false;
      stepper.setPosition(atof(s));
      break;
    case 't':
      sweepActive = false;
      stepper.setTorque(atof(s));
      break;
    case 'l':
      stepper.setComplianceTorque(atof(s));
      break;
    case 'm':
      stepper.setTorqueLimit(atof(s));
      break;
    case 'g':
      stepper.setResponse((uint8_t)atoi(s));
      break;
    case 'y':
      stepper.setTorqueYieldBand(atof(s));
      break;
    case 'k':
    {
      char *p1 = strchr(s, ',');
      char *p2 = p1 ? strchr(p1 + 1, ',') : nullptr;
      if (p1 && p2)
      {
        *p1 = 0; *p2 = 0;
        stepper.setPositionGains(atof(s), atof(p1 + 1), atof(p2 + 1));
      }
      break;
    }
    case 'v':
    {
      char *p = strchr(s, ',');
      if (p)
      {
        *p = 0;
        stepper.setMaxVelocity(atof(s));
        stepper.setMaxAcceleration(atof(p + 1));
      }
      break;
    }
    case 'z':
      stepper.zeroPosition();
      Serial.println(F("ZEROED"));
      break;
    case 'o':
      stepper.setCoggingComp(atoi(s) != 0);
      Serial.print(F("COMP ")); Serial.println(atoi(s) != 0 ? 1 : 0);
      break;
    case 'w':
      stepper.setCoggingScale(atof(s));
      break;
    case 'C':
      stepper.clearCoggingTable();
      Serial.println(F("TABLE CLEARED"));
      break;
    case 'Y':
      stepper.setCoggingTableValid(atoi(s) != 0);
      Serial.println(F("TABLE VALID SET"));
      break;
    case 'T':
    {
      char *p = s;
      char *comma = strchr(p, ',');
      if (!comma) break;
      *comma = 0;
      uint16_t idx = (uint16_t)strtoul(p, nullptr, 0);
      p = comma + 1;
      while (*p && idx < 2048)
      {
        char *next = strchr(p, ',');
        if (next) *next = 0;
        stepper.setCoggingEntry(idx++, (int16_t)strtol(p, nullptr, 0));
        if (!next) break;
        p = next + 1;
      }
      Serial.println(F("OK"));
      break;
    }
    case 'B':
    {
      // B<ampDeg>,<periodMs>,<cycles>
      char *p1 = strchr(s, ',');
      char *p2 = p1 ? strchr(p1 + 1, ',') : nullptr;
      if (p1 && p2)
      {
        *p1 = 0; *p2 = 0;
        sweepAmp = atof(s);
        sweepPeriodMs = atof(p1 + 1);
        sweepCycles = (uint32_t)atoi(p2 + 1);
        if (sweepPeriodMs < 200.0f) sweepPeriodMs = 200.0f;
        if (sweepCycles < 1) sweepCycles = 1;
        sweepBase = stepper.getPositionDeg();
        sweepStartMs = millis();
        sweepNextMs = sweepStartMs;
        sweepActive = true;
        Serial.print(F("SWEEP START base=")); Serial.println(sweepBase, 3);
      }
      break;
    }
    case 'X':
      if (sweepActive)
      {
        stepper.torque.setPositionImmediate(sweepBase);
        sweepActive = false;
      }
      Serial.println(F("SWEEP STOP"));
      break;
    case 'q':
      streamHz = (uint32_t)atoi(s);
      if (streamHz > 500) streamHz = 500;
      streamLast = micros();
      if (streamHz == 0) Serial.println(F("STREAM OFF"));
      break;
    case 'h':
    default:
      printHelp();
      break;
  }
}

void setup()
{
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) delay(1);
  Serial.print(F("RIG READY UID "));
  Serial.print(HAL_GetUIDw0(), HEX); Serial.print(' ');
  Serial.print(HAL_GetUIDw1(), HEX); Serial.print(' ');
  Serial.println(HAL_GetUIDw2(), HEX);
}

void loop()
{
  while (Serial.available())
  {
    char ch = (char)Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n')
    {
      lineBuf[lineLen] = 0;
      handleLine(lineBuf);
      lineLen = 0;
    }
    else if (lineLen < sizeof(lineBuf) - 1)
    {
      lineBuf[lineLen++] = ch;
    }
  }

  if (initialized)
  {
    handleSweep();
    if (streamHz > 0)
    {
      uint32_t nowUs = micros();
      uint32_t periodUs = 1000000UL / streamHz;
      if ((uint32_t)(nowUs - streamLast) >= periodUs)
      {
        // Avoid catch-up bursts if the host was slow.
        streamLast = nowUs;
        streamLine();
      }
    }
  }
}
