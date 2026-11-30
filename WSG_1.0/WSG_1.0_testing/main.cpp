#include <Arduino.h>
// WSG 4.0 Rev 1 - bring-up test, step 5: ESP + charger + analog rails + DAC + ADC + NAND ID
// PlatformIO: see platformio.ini. Arduino IDE: Board "ESP32S3 Dev Module",
// USB CDC On Boot = Enabled, USB Mode = Hardware CDC and JTAG, Flash Size = 8MB, PSRAM = Disabled.
// Pin numbers below are GPIOs, read from the Rev 1 board file.
//
// Keys in the serial monitor (single character, no Enter needed):
//   0 = analog rails off (SPI pins released first)
//   1 = AFE_EN on  -> 3V3A on, DAC configured and set to 1.65 V
//   2 = AFE_EN + EXC_EN on (DAC stays as set)
//   h = DAC to 1.650 V (midscale, the normal VREF_1V65 value)
//   q = DAC to 0.825 V (quarter, proves the DAC really follows writes)
//   z = DAC to 0 V
//   d = DAC sweep: each press steps to the next of 409, 818 ... 4090 (the team sheet's DAC Bias
//       levels) and prints the expected TP4 voltage; h/q/z end the sweep
//   a = ADC test: (turns on stage 2), resets the ADC, checks READY / ID / mode pins,
//       enables the 4 channels, then the report prints the channels every 3 s
//   n = NAND test (U11, W25N04KV): read-only - reset, JEDEC ID (expect EF AA 23), status registers
//   b = toggle BUCK_MODE (TPS63802 MODE pin): LOW = power save (default), HIGH = forced PWM
//   r = print the report now
// Board starts with both rails OFF and the SPI pins released (inputs).
//
// How each test proves the part works (board 2 results in the testing tracker):
//  - ESP32-S3 / USB: Windows enumerates "USB JTAG/serial debug unit" (VID 0x303A) and this
//    sketch flashes and runs = module power, crystal, flash and the D+/D- path all work.
//  - Charger U7 (BQ25180): answers I2C at 0x6A = SDA/SCL joints + pull-ups; registers
//    0x03-0x0C read their datasheet defaults = real chip, sane state; STAT1/FLAG0 = 0 = no faults.
//  - CHG_INT: reads high when idle = R33 pull-up and pin joint OK (event pulse needs a battery).
//  - VBAT_SENSE: about half the charger's BAT voltage = 1M/1M divider and ESP ADC1 work.
//  - Rails: TP2 (3V3A) and TP3 (EXC_2V5) turn on/off with AFE_EN/EXC_EN and TP1 doesn't dip
//    = FB1, U10 and U9 work, the enable lines reach them, and nothing on the rails is shorted.
//  - DAC U2: TP4 follows every code written (1.65 / 0.825 / 0 V) = power, SPI pins, output OK;
//    C26 at 2.5 V = its internal reference runs. (The DAC can't be read back, so TP4 is the proof.)
//  - ADC U1: READY, UNLOCK, ID, STAT_M2 and every config ack correct = power, clock (Y1),
//    all SPI pins and the M0/M1/M2 straps OK. AIN3 matching the meter (R49 - TP4) and the
//    h->q step matching the DAC step = reference and scale are right (caught the 9% error).
//  - TMP235 U6: AIN3 + VREF = 0.5 V + 10 mV/C, a plausible room temperature = sensor works.
//  - NAND U11: JEDEC ID EF AA 23 = power and the CS/CLK/DI/DO joints work (read-only test).
//  - BUCK_MODE: TP1 AC ripple the same or lower with forced PWM = the MODE pin reaches U8.
//
// DAC60501 notes (SBAS794E):
//  - 24-bit SPI frame: command byte + 16-bit data, sampled on SCLK falling edge (SPI mode 1).
//  - With VDD = 3.3 V, the internal 2.5 V reference is only allowed with REF-DIV = 1
//    (VREFIO <= 0.5 x VDD when REF-DIV = 0). The reset value is REF-DIV = 0, which
//    triggers the reference alarm and holds VOUT at 0 V. So GAIN must be written to
//    0x0101 (REF-DIV = 1, BUFF-GAIN = 2x) first: full scale = 2.5 / 2 x 2 = 2.5 V.
//  - 12-bit code is left aligned in the 16-bit DAC register (code << 4).
//  - Wait > 250 us after VDD (3V3A) rises before talking to it.
//
// ADS131A04 notes (SBAS590E), Rev 1 straps: M0 = IOVDD (async interrupt), M1 = IOVDD
// (32-bit words), M2 = GND (Hamming off). SPI mode 1. Commands are 16 bits in the top of
// word 0; each command's response comes back in word 0 of the NEXT frame.
//  - After reset it answers NULL with READY = 0xFF04 (1-word frames) until UNLOCK (0x0655).
//  - We set D_SYS_CFG.FIXED = 1 so every frame after that is 6 words
//    (status + 4 channels + CRC slot) and the frame length never changes under us.
//  - VNCP (pin 11) is tied straight to AVSS on Rev 1 = charge pump UNUSED, so
//    A_SYS_CFG.VNCPEN must stay 0. A_SYS_CFG = 0x60 (default): high-res mode, external ref.
//  - Reference = REFEXT = EXC_2V5 through R27 (ratiometric) -> needs EXC_EN on (stage 2).
//  - Data: 24-bit two's complement in the top 24 bits of each 32-bit word.
//    Volts = code / 2^23 x 2.5 V (gain 1). Default clocks: 16.384 MHz /8 /8 /400 = 640 SPS.
//  - AIN0-2 = INA outputs (U3/U4/U5) vs VREF_1V65; AIN3 = TMP235 (U6) vs VREF_1V65.

#include <Wire.h>
#include <SPI.h>

const int PIN_SDA       = 34;  // I2C_SDA  -> BQ25180
const int PIN_SCL       = 35;  // I2C_SCL  -> BQ25180
const int PIN_CHG_INT   = 36;  // BQ25180 /INT (open drain, 10k pull-up)
const int PIN_AFE_EN    = 37;  // U10 TPS22916 load switch: 3V3 -> 3V3A (TP2)
const int PIN_EXC_EN    = 38;  // U9 LP5907 enable: 3V3A -> EXC_2V5 (TP3)
const int PIN_BUCK_MODE = 15;  // TPS63802 MODE: LOW = power save, HIGH = forced PWM
const int PIN_FLASH_CS  = 10;  // NAND chip select (keep high = deselected)
const int PIN_VBAT_SNS  = 1;   // VBAT through 1M/1M divider
const int PIN_FLASH_MOSI = 11; // NAND DI   (U11 pin 5)
const int PIN_FLASH_CLK  = 12; // NAND CLK  (U11 pin 6)
const int PIN_FLASH_MISO = 13; // NAND DO   (U11 pin 2)   NAND is on the always-on 3V3 rail

// Analog SPI bus (ADC + DAC share SCLK/MOSI), all through 1k series resistors
const int PIN_A_SCLK    = 5;   // R55 -> ADC_SCLK
const int PIN_A_MOSI    = 6;   // R56 -> ADC_MOSI
const int PIN_A_MISO    = 7;   // ADC_MISO (ADC only; the DAC has no data out)
const int PIN_DAC_CS    = 4;   // R58 -> DAC_CS (DAC SYNC)
const int PIN_ADC_CS    = 14;  // R54 -> ADC_CS
const int PIN_ADC_RST   = 9;   // R57 -> ADC_RST (100k pull-up R38 to 3V3A)
const int PIN_ADC_DRDY  = 8;   // ADC_DRDY, active low (input only)

const uint8_t BQ25180_ADDR = 0x6A;

const uint8_t  DAC_REG_GAIN = 0x04;
const uint8_t  DAC_REG_DATA = 0x08;
const uint16_t DAC_GAIN_VAL = 0x0101;   // REF-DIV = 1, BUFF-GAIN = 1 (2x) -> 0..2.5 V
const float    DAC_FS_V     = 2.5f;

int  railStage = 0;            // 0 = off, 1 = AFE on, 2 = AFE + EXC on
bool afeOn = false;
bool excOn = false;
bool spiUp = false;
int  dacCode = -1;             // last code written, -1 = never written
bool adcReady = false;         // ADC unlocked, configured and converting
bool buckPwm = false;          // BUCK_MODE pin state (false = LOW = power save, the pull-down default)
int  adcWords = 1;             // words per SPI frame the ADC currently expects
const float ADC_VREF_V = 2.5f; // REFEXT = EXC_2V5

void setRails(int stage);

uint8_t bqRead(uint8_t reg, bool &ok) {
  Wire.beginTransmission(BQ25180_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) { ok = false; return 0; }
  if (Wire.requestFrom(BQ25180_ADDR, (uint8_t)1) != 1) { ok = false; return 0; }
  ok = true;                                     // an ACK + byte back = chip present and I2C joints good
  return Wire.read();
}

// ---------- analog SPI bus: only driven while 3V3A is on ----------
void analogBusUp() {
  if (spiUp) return;
  pinMode(PIN_DAC_CS, OUTPUT);  digitalWrite(PIN_DAC_CS, HIGH);
  pinMode(PIN_ADC_CS, OUTPUT);  digitalWrite(PIN_ADC_CS, HIGH);
  SPI.begin(PIN_A_SCLK, PIN_A_MISO, PIN_A_MOSI, -1);
  spiUp = true;
}

void analogBusDown() {          // tri-state everything before 3V3A drops
  if (spiUp) SPI.end();
  spiUp = false;
  pinMode(PIN_A_SCLK, INPUT);
  pinMode(PIN_A_MOSI, INPUT);
  pinMode(PIN_A_MISO, INPUT);
  pinMode(PIN_DAC_CS, INPUT);
  pinMode(PIN_ADC_CS, INPUT);
  pinMode(PIN_ADC_RST, INPUT);
}

void dacWrite(uint8_t reg, uint16_t val) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
  digitalWrite(PIN_DAC_CS, LOW);
  SPI.transfer(reg);
  SPI.transfer16(val);
  digitalWrite(PIN_DAC_CS, HIGH);   // DAC updates on this rising edge
  SPI.endTransaction();
}

void dacSetCode(int code) {
  if (!afeOn || !spiUp) { Serial.println(">> DAC: rails are off - press 1 first"); return; }
  if (code < 0) code = 0;
  if (code > 4095) code = 4095;
  dacWrite(DAC_REG_GAIN, DAC_GAIN_VAL);          // rewrite every time: harmless, survives a DAC POR
  // Pass = TP4 reads the printed voltage: proves DAC power, reference, SCLK/MOSI/CS joints and VOUT.
  dacWrite(DAC_REG_DATA, (uint16_t)(code << 4));
  dacCode = code;
  Serial.printf(">> DAC: code %d -> expect TP4 = %.3f V (and C26 = 2.5 V)\n",
                code, DAC_FS_V * code / 4096.0f);
}

// DAC sweep (key d): the same 10 digital levels as the team's "DAC Bias Testing" table.
// Each press steps to the next level; measure TP4 with the meter and type it into the
// Team Format tab. Pass = every step lands near code/4096 x 2.5 V (straight-line transfer).
// TP4 is VREF_1V65 (INA REF pins + ADC AINxN), so all levels stay inside the 0-3.3 V rails.
const int DAC_SWEEP[] = {409, 818, 1227, 1636, 2045, 2454, 2863, 3272, 3681, 4090};
const int DAC_SWEEP_N = sizeof(DAC_SWEEP) / sizeof(DAC_SWEEP[0]);
int dacSweepIdx = -1;          // -1 = not sweeping

void dacSweepStep() {
  if (!afeOn || !spiUp) { Serial.println(">> DAC: rails are off - press 1 first"); return; }
  dacSweepIdx = (dacSweepIdx + 1) % DAC_SWEEP_N;
  Serial.printf(">> DAC sweep step %d of %d\n", dacSweepIdx + 1, DAC_SWEEP_N);
  dacSetCode(DAC_SWEEP[dacSweepIdx]);
  if (dacSweepIdx == DAC_SWEEP_N - 1)
    Serial.println(">> last step - d starts again at 409, h puts the bias back to 1.650 V");
}


// ---------- ADC ----------
void adcFrame(uint16_t cmd, int words, uint32_t *rx) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
  digitalWrite(PIN_ADC_CS, LOW);
  for (int i = 0; i < words; i++) {
    uint32_t r = SPI.transfer32(i == 0 ? ((uint32_t)cmd << 16) : 0);
    if (rx) rx[i] = r;
  }
  digitalWrite(PIN_ADC_CS, HIGH);
  SPI.endTransaction();
  delayMicroseconds(20);
}

uint16_t adcCmd(uint16_t cmd) {           // send a command, then a NULL frame to fetch its response
  uint32_t rx[6];
  adcFrame(cmd, adcWords, rx);
  adcFrame(0x0000, adcWords, rx);
  return rx[0] >> 16;
}

bool adcCheck(const char *what, uint16_t got, uint16_t want) {
  bool ok = (got == want);
  Serial.printf("   %-34s 0x%04X  (expect 0x%04X)  %s\n", what, got, want, ok ? "OK" : "<-- FAIL");
  return ok;
}

bool adcInit() {
  adcReady = false;
  if (railStage < 2) setRails(2);            // ADC reference is EXC_2V5
  Serial.println(">> ADC test");
  pinMode(PIN_ADC_RST, OUTPUT);
  digitalWrite(PIN_ADC_RST, LOW);  delay(2);  // hardware reset
  digitalWrite(PIN_ADC_RST, HIGH); delay(10); // POR takes up to 4.5 ms
  adcWords = 1;

  uint32_t rx[6];
  uint16_t r = 0;
  int tries = 0;
  for (tries = 1; tries <= 50; tries++) {     // first SCLK only wakes the interface
    adcFrame(0x0000, 1, rx);
    r = rx[0] >> 16;
    if (r == 0xFF04) break;
    delay(2);
  }
  // READY = 0xFF04: ADC powered, clocked by Y1, out of reset, and DOUT/SCLK/CS work.
  Serial.printf("   %-34s 0x%04X  (expect 0xFF04)  %s  [%d tries]\n", "READY word", r,
                r == 0xFF04 ? "OK" : "<-- FAIL", tries > 50 ? 50 : tries);
  if (r != 0xFF04) {
    if (r == 0xFFFF)      Serial.println("   MISO reads all 1s: the ADC is not driving DOUT (power, clock, CS/SCLK/DOUT joints).");
    else if (r == 0x0000) Serial.println("   MISO reads all 0s: DOUT stuck low or the ADC is still in reset.");
    else                  Serial.println("   Unexpected word: check SCLK / DIN / DOUT joints and the M0/M1 straps.");
    return false;
  }

  bool ok = true;
  ok &= adcCheck("UNLOCK ack", adcCmd(0x0655), 0x0655);                 // echo = DIN reaches the ADC

  adcFrame(0x4C3E, 1, rx);                    // WREG D_SYS_CFG = 0x3E (FIXED = 1): 6-word frames from now on
  adcWords = 6;
  adcFrame(0x0000, 6, rx);
  ok &= adcCheck("D_SYS_CFG = 0x3E (fixed frames)", rx[0] >> 16, 0x2C3E); // register write + readback work

  uint16_t id  = adcCmd(0x2000);              // RREG ID_MSB
  ok &= adcCheck("ID_MSB (4 channels)", id, 0x2004);                    // it really is an ADS131A04
  uint16_t rev = adcCmd(0x2100);              // RREG ID_LSB
  Serial.printf("   %-34s 0x%04X  (revision, any value)\n", "ID_LSB", rev);
  ok &= adcCheck("STAT_M2 (M2=GND M1=IOVDD M0=IOVDD)", adcCmd(0x2700), 0x2705); // strap resistors R1/R2/R3 right
  uint16_t ss = adcCmd(0x2500);               // RREG STAT_S
  Serial.printf("   %-34s 0x%04X  (0x2500 = no SPI/startup faults)\n", "STAT_S", ss); // 0 = clean power-up
  ok &= adcCheck("A_SYS_CFG = 0x60 (pump off, ext ref)", adcCmd(0x4B60), 0x2B60); // VNCPEN stays 0 (VNCP tied to AVSS)
  ok &= adcCheck("ADC_ENA = 0x0F (4 channels)", adcCmd(0x4F0F), 0x2F0F);   // all four channels enabled
  ok &= adcCheck("WAKEUP ack", adcCmd(0x0033), 0x0033);                   // converting; DRDY should now toggle

  adcReady = ok;
  Serial.println(ok ? ">> ADC configured and converting" : ">> ADC setup had a failure (see above)");
  return ok;
}

void adcPrintChannels() {
  if (!adcReady) { Serial.println(">> ADC not running (press a)"); return; }
  const int N = 16;
  double sum[4] = {0, 0, 0, 0};
  uint16_t stat = 0;
  int got = 0;
  for (int i = 0; i < N + 4; i++) {           // throw away 4 frames (filter settling), average N
    unsigned long t0 = millis();
    while (digitalRead(PIN_ADC_DRDY) == HIGH) {
      if (millis() - t0 > 50) { Serial.println(">> ADC: DRDY never went low - no conversions"); return; }
    }
    uint32_t rx[6];
    adcFrame(0x0000, 6, rx);
    stat = rx[0] >> 16;
    if (i < 4) continue;
    for (int ch = 0; ch < 4; ch++) sum[ch] += (double)((int32_t)rx[1 + ch] >> 8);
    got++;
  }
  // Accuracy check: AIN3 should equal the meter's R49 minus TP4, and an h->q DAC step should
  // move AIN3 by the same amount the meter sees at TP4. Both matching = reference and scale right.
  static const char *name[4] = {"AIN0 (INA U3 - VREF)", "AIN1 (INA U4 - VREF)",
                                "AIN2 (INA U5 - VREF)", "AIN3 (TMP235 - VREF)"};
  Serial.printf(">> ADC status word 0x%04X (0x22xx = STAT_1; bit1 F_DRDY just means we skip frames)\n", stat);
  for (int ch = 0; ch < 4; ch++) {
    double code = sum[ch] / got;
    double v = code / 8388608.0 * ADC_VREF_V;
    Serial.printf("   %-22s code %9.0f  = %+.4f V", name[ch], code, v);
    if (ch == 3 && dacCode >= 0) {
      double vref = DAC_FS_V * dacCode / 4096.0;   // AIN3N sits on VREF_1V65 = the DAC output
      double vtemp = v + vref;
      Serial.printf("   -> TMP235 %.3f V = %.1f C", vtemp, (vtemp - 0.5) / 0.010);
    }
    Serial.println();
  }
}


// ---------- NAND (U11, W25N04KV) - read-only ----------
SPIClass flashSPI(HSPI);
bool flashUp = false;

void nandTest() {
  if (!flashUp) { flashSPI.begin(PIN_FLASH_CLK, PIN_FLASH_MISO, PIN_FLASH_MOSI, -1); flashUp = true; }
  SPISettings fs(1000000, MSBFIRST, SPI_MODE0);
  Serial.println(">> NAND test (read-only: no erase, no program)");

  flashSPI.beginTransaction(fs);                 // device reset (FFh)
  digitalWrite(PIN_FLASH_CS, LOW);  flashSPI.transfer(0xFF);  digitalWrite(PIN_FLASH_CS, HIGH);
  flashSPI.endTransaction();
  delay(2);

  uint8_t id[3];
  flashSPI.beginTransaction(fs);                 // JEDEC ID: 9Fh + 8 dummy clocks + 3 bytes
  digitalWrite(PIN_FLASH_CS, LOW);
  flashSPI.transfer(0x9F); flashSPI.transfer(0x00);
  for (int i = 0; i < 3; i++) id[i] = flashSPI.transfer(0x00);
  digitalWrite(PIN_FLASH_CS, HIGH);
  flashSPI.endTransaction();
  // EF AA 23 = Winbond W25N04KV answering: proves U11 power and its CS/CLK/DI/DO joints.
  bool ok = (id[0] == 0xEF && id[1] == 0xAA && id[2] == 0x23);
  Serial.printf("   JEDEC ID %02X %02X %02X  (expect EF AA 23 = Winbond W25N04KV)  %s\n",
                id[0], id[1], id[2], ok ? "OK" : "<-- FAIL");
  if (!ok) {
    if (id[0] == 0xEF && id[1] == 0xAA) Serial.println("   Winbond SPI NAND, but a different size (AA21 = 1 Gbit, AA22 = 2 Gbit).");
    else if (id[0] == 0xFF && id[1] == 0xFF) Serial.println("   All 1s: nothing is driving DO - U11 not fitted, or a CS / CLK / DO / power joint is open.");
    else if (id[0] == 0x00 && id[1] == 0x00) Serial.println("   All 0s: DO stuck low, or the chip has no power.");
    else Serial.println("   Unexpected bytes: check the DI / CLK / DO joints.");
  }

  static const uint8_t regs[3] = {0xA0, 0xB0, 0xC0};
  static const char *rname[3] = {"SR-1 protection", "SR-2 configuration", "SR-3 status"};
  for (int r = 0; r < 3; r++) {                 // Read Status Register: 0Fh + address
    flashSPI.beginTransaction(fs);
    digitalWrite(PIN_FLASH_CS, LOW);
    flashSPI.transfer(0x0F); flashSPI.transfer(regs[r]);
    uint8_t v = flashSPI.transfer(0x00);
    digitalWrite(PIN_FLASH_CS, HIGH);
    flashSPI.endTransaction();
    Serial.printf("   %-20s (%02Xh) = 0x%02X\n", rname[r], regs[r], v);
  }
}

// ---------- converter mode ----------
void toggleBuckMode() {
  buckPwm = !buckPwm;
  digitalWrite(PIN_BUCK_MODE, buckPwm ? HIGH : LOW);   // pass = TP1 AC ripple same or lower when HIGH
  Serial.printf(">> BUCK_MODE %s: %s\n", buckPwm ? "HIGH" : "LOW",
                buckPwm ? "forced PWM - TP1 AC ripple should be the same or lower" : "power save (default)");
}

// ---------- rails ----------
void printRails() {
  static const char *expect[] = {
    "expect TP2 ~0 V,  TP3 ~0 V",
    "expect TP2 3.3 V, TP3 ~0 V",
    "expect TP2 3.3 V, TP3 2.5 V"};
  Serial.printf(">> RAILS stage %d: AFE_EN=%s EXC_EN=%s   (%s)\n", railStage,
                afeOn ? "HIGH" : "LOW", excOn ? "HIGH" : "LOW", expect[railStage]);
}

void setRails(int stage) {
  // Pass = TP2/TP3 follow each stage and TP1 stays 3.3 V: rails switch, nothing shorted.
  if (stage == 0) {
    digitalWrite(PIN_EXC_EN, LOW);  excOn = false;   // excitation off first
    delay(5);
    analogBusDown();                                 // release SPI pins before the rail drops
    digitalWrite(PIN_AFE_EN, LOW);  afeOn = false;
    dacCode = -1;
    dacSweepIdx = -1;
  } else {
    bool wasOff = !afeOn;
    digitalWrite(PIN_AFE_EN, HIGH); afeOn = true;
    if (wasOff) {
      delay(5);                                      // 3V3A up + DAC 250 us POR delay
      analogBusUp();
    }
    if (stage == 1) { digitalWrite(PIN_EXC_EN, LOW);  excOn = false; }
    else            { delay(10); digitalWrite(PIN_EXC_EN, HIGH); excOn = true; }   // U9 runs from 3V3A
  }
  railStage = stage;
  if (stage < 2) adcReady = false;                   // no reference / no power: ADC must be re-initialised
  printRails();
  if (stage > 0 && dacCode < 0) dacSetCode(2703);    // 2703/4096 x 2.5 V = 1.650 V
}

// ---------- report ----------
void printReport() {
  Serial.println("\n=== WSG bring-up ===   keys: 0/1/2 rails, h/q/z DAC, d DAC sweep, a ADC, n NAND, b buck mode, r reprint");
  printRails();
  Serial.printf(">> BUCK_MODE %s\n", buckPwm ? "HIGH (forced PWM)" : "LOW (power save)");
  if (dacCode >= 0) Serial.printf(">> DAC code %d (expect TP4 = %.3f V)\n", dacCode, DAC_FS_V * dacCode / 4096.0f);
  else              Serial.println(">> DAC not set (rails off)");
  Serial.printf("Chip: %s rev %d, %d cores, flash %u MB\n",
                ESP.getChipModel(), ESP.getChipRevision(), ESP.getChipCores(),
                ESP.getFlashChipSize() / (1024 * 1024));

  // I2C scan: expect exactly one device, the BQ25180 at 0x6A (proves the bus, pull-ups and U7).
  Serial.print("I2C devices:");
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.printf(" 0x%02X", a); found++; }
  }
  Serial.println(found ? "" : " none");

  // 0x03-0x0C should read the power-up defaults (46 05 2C 56 84 4D 11 40 00 C0); STAT1/FLAG0 = 0 = no faults.
  Serial.print("BQ25180 regs 0x00-0x0C:");
  for (uint8_t r = 0; r <= 0x0C; r++) {
    bool ok;
    uint8_t v = bqRead(r, ok);
    if (ok) Serial.printf(" %02X", v); else Serial.print(" --");
  }
  Serial.println();
  Serial.printf("CHG_INT pin: %s\n", digitalRead(PIN_CHG_INT) ? "high (idle)" : "LOW"); // high = R33 pull-up + joint OK
  uint32_t mv = analogReadMilliVolts(PIN_VBAT_SNS);   // about half of BAT = divider + ESP ADC1 OK
  Serial.printf("VBAT_SENSE: %u mV at pin -> ~%u mV at BAT\n", (unsigned)mv, (unsigned)(2 * mv));
  if (adcReady) adcPrintChannels();
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case '0': case '1': case '2': setRails(c - '0'); break;
      case 'h': case 'H': dacSweepIdx = -1; dacSetCode(2703); break;   // 1.650 V
      case 'q': case 'Q': dacSweepIdx = -1; dacSetCode(1352); break;   // 0.825 V
      case 'z': case 'Z': dacSweepIdx = -1; dacSetCode(0);    break;   // 0 V
      case 'd': case 'D': dacSweepStep();   break;   // next DAC sweep level
      case 'a': case 'A': if (adcInit()) adcPrintChannels(); break;
      case 'n': case 'N': nandTest();       break;
      case 'b': case 'B': toggleBuckMode(); break;
      case 'r': case 'R': printReport();    break;
      default: break;
    }
  }
}

void setup() {
  // Everything starts in a known, safe state: analog rails OFF, analog SPI released.
  pinMode(PIN_AFE_EN, OUTPUT);    digitalWrite(PIN_AFE_EN, LOW);
  pinMode(PIN_EXC_EN, OUTPUT);    digitalWrite(PIN_EXC_EN, LOW);
  pinMode(PIN_BUCK_MODE, OUTPUT); digitalWrite(PIN_BUCK_MODE, LOW);
  pinMode(PIN_FLASH_CS, OUTPUT);  digitalWrite(PIN_FLASH_CS, HIGH);
  pinMode(PIN_CHG_INT, INPUT);
  pinMode(PIN_ADC_DRDY, INPUT);
  analogBusDown();

  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);

  Wire.begin(PIN_SDA, PIN_SCL, 100000);
}

void loop() {
  printReport();
  unsigned long t0 = millis();
  while (millis() - t0 < 3000) {   // report every 3 s, react to keys immediately
    handleSerial();
    delay(10);
  }
}