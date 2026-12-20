/**
 * uStepper S32 - manual compliant-position test (COM4, 40 % max torque)
 *
 * This is the compliant-position controller running on the direct-current
 * vector backend with the measured COM4 detent-order ripple table built in
 * and enabled by default. It is intended for manual feel tests on the bench.
 *
 * Defaults: 200 steps, 0.42 N.m, 1.7 A, response 3, yield band 2.0 deg,
 * strict maximum counter-torque 40 %, detent compensation ON.
 *
 * Serial commands (115200 baud, newline):
 *   p<deg>   position reference (default 0)
 *   l<pct>   strict maximum counter-torque (default 40)
 *   y<deg>   yield band in mechanical degrees (default 2.0)
 *   o<0|1>   detent compensation off/on (default on; compare o0 vs o1)
 *   w<scale> compensation scale/sign (default 1.0)
 *   g<1..5>  response preset (1 soft ... 5 stiff; default 3)
 *   k<kp>,<kd>,<ki> custom gains (advanced)
 *   t0       release torque (zero torque command; coils stay enabled at 0 A)
 *   z        zero position at the current shaft angle
 *   s        status
 *   h        help
 */
#include <UstepperS32.h>
#include "table.h"

UstepperS32 stepper;

static char line[80];
static uint8_t len = 0;
static uint32_t lastPrint = 0;
static uint8_t responseLevel = 0;
static uint32_t streamHz = 0;
static uint32_t streamLast = 0;
static char streamOut[160];

static void streamLine()
{
  long posM = lroundf(stepper.getPositionDeg() * 1000.0f);
  long velC = lroundf(stepper.torque.getVelocityDegPerSec() * 100.0f);
  long netC = lroundf(stepper.getTorque() * 100.0f);
  long actC = lroundf(stepper.torque.getActuatorTorquePercent() * 100.0f);
  long compC = lroundf(stepper.torque.getCompTorquePercent() * 100.0f);
  int n = snprintf(streamOut, sizeof(streamOut),
                   "D %lu %ld %ld %ld %ld %ld %u %lu %lu\n",
                   (unsigned long)millis(), posM, velC, netC, actC, compC,
                   (unsigned)stepper.torque.getRawAbsolute(),
                   (unsigned long)stepper.getLoopTimeUs(),
                   (unsigned long)stepper.torque.getMaxLoopTimeUs());
  if (n > 0) Serial.write((const uint8_t *)streamOut, (size_t)n);
}

static void printStatus()
{
  Serial.print(F("pos=")); Serial.print(stepper.getPositionDeg(), 2);
  Serial.print(F(" deg  vel=")); Serial.print(stepper.torque.getVelocityDegPerSec(), 1);
  Serial.print(F(" deg/s  torque=")); Serial.print(stepper.getTorque(), 1);
  Serial.print(F(" %  current=")); Serial.print(stepper.getCurrentA(), 3);
  Serial.print(F(" A  limit=")); Serial.print(stepper.torque.getComplianceTorquePct(), 1);
  Serial.print(F(" %"));
  Serial.print(F("  y=")); Serial.print(stepper.torque.getYieldBandDeg(), 2);
  Serial.print(F("  yEff=")); Serial.print(stepper.getEffectiveYieldBandDeg(), 2);
  Serial.print(F("  ol=")); Serial.print(stepper.getLoopOverrunCount());
  Serial.print(F("  comp=")); Serial.print(stepper.torque.isCoggingCompEnabled() ? 1 : 0);
  Serial.print(F("  fault=")); Serial.print(stepper.getTorqueFault());
  Serial.print(F("  out=")); Serial.print(stepper.torque.isOutputsEnabled() ? 1 : 0);
  Serial.print(F("  g=")); Serial.println(responseLevel);
}

static void help()
{
  Serial.println(F("Commands: p<deg> position | l<pct> max torque | y<deg> yield | o<0|1> comp | w<scale> comp scale"));
  Serial.println(F("          g<1..5> response | k<kp>,<kd>,<ki> gains | t0 free | e re-enable | z zero | s status | h help"));
  Serial.println(F("Defaults: 40 % strict max torque, Kp=6 %/deg, Ki=5, quiet hold band 0.35/0.50 deg."));
  Serial.println(F("Compensation is full on the plateau and fades out near the target."));
}

static void handle(char *s)
{
  while (*s == ' ') s++;
  if (!*s) return;
  char c = *s++;
  switch (c)
  {
    case 'p': stepper.setPosition(atof(s)); break;
    case 'l': stepper.setComplianceTorque(atof(s)); break;
    case 'y': stepper.setTorqueYieldBand(atof(s)); break;
    case 'o': stepper.setCoggingComp(atoi(s) != 0); Serial.print(F("comp=")); Serial.println(stepper.torque.isCoggingCompEnabled() ? 1 : 0); break;
    case 'w': stepper.setCoggingScale(atof(s)); break;
    case 'f':
    {
      // f<percent>[,<deadbandDeg>,<rampDeg>]
      char *p1 = strchr(s, ',');
      char *p2 = p1 ? strchr(p1 + 1, ',') : nullptr;
      float pct = atof(s);
      float db = 0.1f, ramp = 0.2f;
      if (p1)
      {
        if (p2) *p2 = 0;
        *p1 = 0;
        db = atof(p1 + 1);
        if (p2) ramp = atof(p2 + 1);
      }
      stepper.setStictionComp(pct, db, ramp);
      Serial.print(F("stiction comp=")); Serial.print(pct);
      Serial.print(F(" db=")); Serial.print(db);
      Serial.print(F(" ramp=")); Serial.println(ramp);
      break;
    }
    case 't': stepper.setTorque(0.0f); Serial.println(F("torque released (zero torque command)")); break;
    case 'e':
      stepper.enableTorqueOutputs();
      Serial.println(F("outputs enabled / fault cleared"));
      break;
    case 'z': stepper.zeroPosition(); Serial.println(F("position zeroed")); break;
    case 's': printStatus(); break;
    case 'q':
      streamHz = (uint32_t)atoi(s);
      if (streamHz > 500) streamHz = 500;
      streamLast = micros();
      if (streamHz == 0) Serial.println(F("STREAM OFF"));
      break;
    case 'h': help(); break;
    case 'g':
    {
      uint8_t level = (uint8_t)atoi(s);
      if (level < 1) level = 1;
      if (level > 5) level = 5;
      responseLevel = level;
      stepper.setResponse(level);
      Serial.print(F("response preset ")); Serial.println(level);
      break;
    }
    case 'k':
    {
      char *p1 = strchr(s, ',');
      char *p2 = p1 ? strchr(p1 + 1, ',') : nullptr;
      if (p1)
      {
        if (p2) *p2 = 0;
        *p1 = 0;
        float kp = atof(s);
        float kd = atof(p1 + 1);
        float ki = p2 ? atof(p2 + 1) : 0.0f;
        stepper.setPositionGains(kp, kd, ki);
        responseLevel = 0;
        Serial.print(F("custom gains: kp=")); Serial.print(kp);
        Serial.print(F(" kd=")); Serial.print(kd);
        Serial.print(F(" ki=")); Serial.println(ki);
      }
      break;
    }
    default: break;
  }
}

void setup()
{
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && (millis() - t0) < 2000) delay(1);

  Serial.println(F("uStepper S32 manual compliant-position test (COM4, 40 % max)"));
  stepper.setup(TORQUE, 200);
  if (!stepper.isTorqueReady())
  {
    Serial.println(F("TORQUE calibration failed: keep the shaft free and stationary, then reset."));
    return;
  }
  stepper.setMotorParameters(0.42f, 1.7f, 200);
  stepper.setTorqueLimit(100.0f);
  stepper.setComplianceTorque(40.0f);
  stepper.setTorqueYieldBand(2.0f);
  // Low bandwidth PI: gentle integral trims friction while the quiet hold
  // band stops all drive near the target, preventing standstill vibration.
  // NOTE: manual gains use an effective yield band of limit/Kp = 40/6 = 6.67 deg.
  responseLevel = 0;
  stepper.setPositionGains(6.0f, 0.0f, 5.0f);
  stepper.setStictionComp(0.0f, 0.1f, 0.2f);
  stepper.setHoldBand(0.35f, 0.50f);
  stepper.setMaxVelocity(40.0f);
  stepper.setMaxAcceleration(300.0f);

  // Load and enable the measured COM4 ripple compensation table.
  for (uint16_t i = 0; i < 2048; i++)
    stepper.setCoggingEntry(i, COM4_DETENT_TABLE[i]);
  stepper.setCoggingTableValid(true);
  stepper.setCoggingComp(true);

  stepper.zeroPosition();
  stepper.setPosition(0.0f);
  help();
  printStatus();
}

void loop()
{
  while (Serial.available())
  {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n')
    {
      line[len] = 0;
      handle(line);
      len = 0;
    }
    else if (len < sizeof(line) - 1)
    {
      line[len++] = c;
    }
  }

  if (streamHz > 0)
  {
    uint32_t nowUs = micros();
    uint32_t periodUs = 1000000UL / streamHz;
    if ((uint32_t)(nowUs - streamLast) >= periodUs)
    {
      streamLast = nowUs;
      streamLine();
    }
  }
  else if (millis() - lastPrint > 500)
  {
    lastPrint = millis();
    printStatus();
  }
}
