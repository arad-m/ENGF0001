// ---------- Pins ----------
const byte Pump1Pin = 6;    // acid (pump A) on D6
const byte Pump2Pin = 4;    // base (pump B) on D4
const byte pHPin    = A0;

// ---------- Calibration (Nano, two-point 4 / 7, checked at pH 10) ----------
const float KpH = 0.010430;   // pH per mV
float pHOffset  = -13.611;

// ---------- Control settings ----------
float pHHi = 5.3;                               // above this -> add acid
float pHLo = 5.1;                               // below this -> add base
const unsigned long SAMPLE_MS = 100;            // read pH
const unsigned long DECIDE_MS = 5000;           // decide, dose and log
const unsigned long PULSE_MS  = 200;            // pump on-time per dose

// ---------- Safety settings ----------
const float PH_MIN_VALID = 2.0;                 // below this = probe fault
const float PH_MAX_VALID = 12.0;                // above this = probe fault
const int   MAX_DOSES    = 20;                  // doses in a row before giving up

// ---------- State ----------
bool Pump1 = 0, Pump2 = 0;
float pH, pHsmoothed;
int doseCount = 0;
byte fault = 0;                                 // 0 = OK, 1 = pH out of range, 2 = too many doses
unsigned long T0, TSample, TDecide, TPulse;

void pumpsOff() {
  Pump1 = 0; Pump2 = 0;
  digitalWrite(Pump1Pin, 0);
  digitalWrite(Pump2Pin, 0);
}

void setFault(byte code) {
  fault = code;
  pumpsOff();
  Serial.println(code == 1 ? "# FAULT 1: pH out of valid range (check probe)"
                           : "# FAULT 2: too many doses without reaching target");
  Serial.println("# Pumps disabled. Press the Nano reset button to clear.");
}

void setup() {
  pinMode(Pump1Pin, OUTPUT);
  pinMode(Pump2Pin, OUTPUT);
  pumpsOff();
  pinMode(pHPin, INPUT);

  Serial.begin(115200);
  analogReadResolution(12);

  pHsmoothed = KpH * analogReadMilliVolts(pHPin) + pHOffset;

  Serial.println("time_ms,pH,pH_smoothed,acid,base,doses,fault");

  T0 = millis();
  TSample = TDecide = TPulse = T0;
}

void loop() {
  T0 = millis();

  // 1) read and smooth pH
  if (T0 - TSample >= SAMPLE_MS) {
    TSample += SAMPLE_MS;
    pH = KpH * analogReadMilliVolts(pHPin) + pHOffset;
    pHsmoothed = 0.8 * pHsmoothed + 0.2 * pH;
  }

  // 2) decide, dose and log
  if (T0 - TDecide >= DECIDE_MS) {
    TDecide += DECIDE_MS;

    if (fault == 0 && (pHsmoothed < PH_MIN_VALID || pHsmoothed > PH_MAX_VALID)) {
      setFault(1);
    }

    if (fault == 0) {
      if (pHsmoothed > pHHi)      { Pump1 = 1; Pump2 = 0; }   // too basic  -> acid
      else if (pHsmoothed < pHLo) { Pump1 = 0; Pump2 = 1; }   // too acidic -> base
      else                        { Pump1 = 0; Pump2 = 0; }

      if (Pump1 || Pump2) {
        doseCount++;
        if (doseCount > MAX_DOSES) {
          setFault(2);
        }
      } else {
        doseCount = 0;                           // back in band
      }
    }

    if (fault == 0) {
      digitalWrite(Pump1Pin, Pump1);
      digitalWrite(Pump2Pin, Pump2);
      TPulse = T0;
    }

    // log line: what the system measured and did this cycle
    Serial.print(T0);               Serial.print(",");
    Serial.print(pH, 2);            Serial.print(",");
    Serial.print(pHsmoothed, 2);    Serial.print(",");
    Serial.print(Pump1);            Serial.print(",");
    Serial.print(Pump2);            Serial.print(",");
    Serial.print(doseCount);        Serial.print(",");
    Serial.println(fault);
  }

  // 3) end the pulse after PULSE_MS
  if ((Pump1 || Pump2) && (T0 - TPulse >= PULSE_MS)) {
    pumpsOff();
  }
}
