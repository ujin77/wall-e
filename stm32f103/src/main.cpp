// wall_e STM32 firmware — tracked chassis motor controller
// Board  : Blue Pill, STM32F103C8T6 (72 MHz), STM32duino core
// Drivers: 2x BTS7960 (IBT-2), motors: 2x GB37-3540 (no encoders)
// Host   : Raspberry Pi over USART1 (PA9 TX, PA10 RX), 115200 8N1,
//          line-based ASCII protocol (see docs/protocol.md). The board's USB is not used.
// Display: SH1107 128x128 1.5" I2C status screen, GME128128-01-IIC (optional, auto-detected)
// Battery: INA226 I2C voltage + current monitor (addr 0x40) on the same bus
// Storage: MB85RC256V I2C FRAM (32 KB, addr 0x50) on the same bus: calibration + settings
//
// Arduino IDE, Tools:
//   Board              : Generic STM32F1 series
//   Board part number  : BluePill F103C8
//   U(S)ART support    : Enabled (generic 'Serial')  -> Serial = USART1 (PA9 TX, PA10 RX)
//   USB support        : None
//   Upload method      : STM32CubeProgrammer (SWD)
// Library: U8g2
//
// Pin map:
//   PA6  TIM3_CH1  LEFT  RPWM        PB12  LEFT  R_EN + L_EN
//   PA7  TIM3_CH2  LEFT  LPWM        PB13  RIGHT R_EN + L_EN
//   PB0  TIM3_CH3  RIGHT RPWM        PA0   free
//   PB1  TIM3_CH4  RIGHT LPWM        PB6/PB7  I2C1 SCL/SDA (OLED, FRAM, INA226)
//   PC13 onboard LED (active low)    PA9/PA10 USART1 TX/RX (host)
//
// Timer usage:
//   TIM3 - PWM for both motors, 20 kHz, 3600 steps (all 4 channels latch together)
//   TIM2 - 1 kHz control tick (ramp, failsafe, PWM update) in its interrupt
//   SysTick - millis()
// Consequences: no analogWrite() on PA6/PA7/PB0/PB1, do not reuse TIM2/TIM3.
//
// Host link notes:
//   - opening the port does not reset the MCU and EV BOOT is sent at power-up only:
//     the host checks the link with V instead of waiting for EV BOOT.
//   - B SCL reports the voltage scale in 0.1 uV per INA226 LSB (nominal 12500 = 1.25 mV).
//   - EV NOFRAM follows EV BOOT when the FRAM does not answer; F reports the storage state.
//   - EV NOINA follows EV BOOT when the INA226 does not answer (B and I give ERR NODATA).

#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <stdlib.h>
#include <string.h>

#define FW_VERSION "0.6.0"

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

static const uint32_t SERIAL_BAUD = 115200;      // USART1, 8N1
static const uint32_t PWM_FREQ_HZ = 20000;       // BTS7960 spec: up to 25 kHz
static const uint32_t CONTROL_HZ  = 1000;        // control tick, 1 tick = 1 ms

// PWM pins are PinName, not Arduino pin numbers: in the F103 pin map PA7, PB0 and PB1 are
// listed first as TIM1_CH1N/CH2N/CH3N. With the plain number HardwareTimer::setMode() looks up
// that TIM1 entry, sees a channel mismatch and calls Error_Handler() (endless loop in setup()).
// The _ALT1 names select the TIM3 entries without AFIO remap.
static const PinName  PIN_L_RPWM   = PA_6;       // TIM3_CH1
static const PinName  PIN_L_LPWM   = PA_7_ALT1;  // TIM3_CH2
static const PinName  PIN_R_RPWM   = PB_0_ALT1;  // TIM3_CH3
static const PinName  PIN_R_LPWM   = PB_1_ALT1;  // TIM3_CH4
static const uint32_t PIN_EN_LEFT  = PB12;
static const uint32_t PIN_EN_RIGHT = PB13;
static const uint32_t STATUS_LED_PIN = PC13;       // active low
static const uint32_t I2C_SCL_PIN  = PB6;         // I2C1: OLED + FRAM + INA226
static const uint32_t I2C_SDA_PIN  = PB7;

// Motors on a tank are mounted mirrored: flip one so that +speed means "forward" for both
static const bool INVERT_LEFT  = false;
static const bool INVERT_RIGHT = true;

// Defaults (all can be changed at runtime via the protocol)
static const uint16_t DEFAULT_ACCEL      = 1000;  // permille per second (0 -> 100% in 1 s)
static const uint16_t DEFAULT_DECEL      = 1000;  // permille per second
static const uint8_t  DEFAULT_MIN_DUTY   = 0;     // duty (0..255) for the smallest non-zero speed
// Duty at 100%: limits average motor voltage. Pack is LiFePO4 4S (resting full ~13.4 V,
// 14.6 V only while charging), motors are 12 V: 255 * 12 / 13.4 ~= 228
static const uint8_t  DEFAULT_MAX_DUTY   = 228;
static const uint16_t DEFAULT_TIMEOUT_MS = 1000;   // failsafe: stop if host is silent this long (0 = off)

static const int16_t SPEED_MAX = 1000;            // protocol speed range: -1000..+1000

// Battery monitor: INA226 module on I2C1 (A0/A1 open or on GND -> 0x40), high side:
// BAT+ -> module input, module output -> BTS7960 + DC-DC. Power the module from 3.3 V: its
// pull-ups go to VCC and the FRAM on the same bus does not tolerate 5 V.
static const uint8_t  INA_I2C_ADDR     = 0x40;
// Current shunt, micro-ohm: R010 on the module = 10000. The INA226 measures up to +-81.92 mV:
// 10 mOhm -> +-8.19 A, an external 50 A / 75 mV shunt (1500) -> +-54.6 A.
static const int32_t  INA_SHUNT_UOHM   = 10000;
// 16 averages, 588 us bus + 588 us shunt conversions, continuous -> a new pair every ~19 ms
static const uint16_t INA_CONFIG       = 0x44DF;
static const uint32_t INA_POLL_MS      = 5;       // how often to look for a finished conversion
static const uint32_t INA_LOST_MS      = 1000;    // no data this long -> ERR NODATA, search again
static const uint32_t INA_PROBE_MS     = 1000;    // search period while the module is missing
static const uint8_t  BAT_FILTER_SHIFT = 4;       // IIR alpha = 1/16 per pair -> tau ~300 ms
// Battery scale K: 0.1 uV per LSB of the bus voltage register, nominal 1.25 mV. B CAL trims it.
static const uint16_t BAT_K_NOMINAL    = 12500;

// FRAM (MB85RC256V): 7-bit address 0x50 + A2..A0 straps. The settings record lives at FRAM_REC_ADDR.
static const uint8_t  FRAM_I2C_ADDR = 0x50;
static const uint16_t FRAM_REC_ADDR = 0x0000;

// OLED
static const uint32_t OLED_FRAME_MS = 200;        // new frame every 200 ms, sent one row per loop pass
static const uint8_t  OLED_CONTRAST = 128;        // 0..255, SH1107 power-up default (U8g2 sets a dim 47)
static const uint32_t LINK_TIMEOUT_MS = 1000;     // "LINK" on screen if the host spoke within this time

// The host link is USART1. With USB CDC enabled the core maps Serial to the USB port instead.
#if defined(USBCON) && defined(USBD_USE_CDC)
#error "Host link is USART1 (PA9/PA10): build with USB support = None"
#endif

// ---------------------------------------------------------------------------
// Interrupt lock (RAII, disables IRQs for the scope)
// ---------------------------------------------------------------------------

class IrqLock {
 public:
  IrqLock() : primask_(__get_PRIMASK()) { __disable_irq(); }
  ~IrqLock() { __set_PRIMASK(primask_); }
 private:
  uint32_t primask_;
};

// ---------------------------------------------------------------------------
// Shared state (main loop <-> control tick ISR)
// ---------------------------------------------------------------------------

struct Motor {
  volatile int16_t target;   // permille, written by main, read by ISR
  volatile int32_t cur_q8;   // current speed, permille << 8 (Q8 fixed point)
  bool invert;
};

static Motor motL = {0, 0, INVERT_LEFT};
static Motor motR = {0, 0, INVERT_RIGHT};

static volatile int32_t  accelStepQ8;     // Q8 permille per tick
static volatile int32_t  decelStepQ8;
static volatile uint32_t pwmPeriod;       // timer ticks per PWM period (ARR + 1)
static volatile uint32_t minTicks;        // compare value for the smallest non-zero speed
static volatile uint32_t maxTicks;        // compare value for 100 %
static uint8_t minDuty = DEFAULT_MIN_DUTY;   // protocol values, 0..255
static uint8_t maxDuty = DEFAULT_MAX_DUTY;

static volatile uint32_t tickCount;       // free-running, 1 ms
static volatile uint32_t lastCmdTick;     // tick of the last valid host command
static volatile uint32_t timeoutTicks;    // 0 = failsafe disabled
static volatile bool     failsafe;        // set by ISR when the host went silent

static uint16_t cfgAccel   = DEFAULT_ACCEL;
static uint16_t cfgDecel   = DEFAULT_DECEL;
static uint16_t cfgTimeout = DEFAULT_TIMEOUT_MS;

static HardwareTimer *pwmTimer;
static HardwareTimer *tickTimer;

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

// permille/s -> Q8 permille per 1 ms tick
static int32_t rateToStepQ8(uint32_t rate) {
  int32_t step = (int32_t)((rate * 256UL) / CONTROL_HZ);
  return step < 1 ? 1 : step;
}

// Protocol duty 0..255 -> timer compare value; 255 gives a constant high output
static uint32_t dutyToTicks(uint8_t duty, uint32_t period) {
  return ((uint32_t)duty * period + 127) / 255;
}

// |speed| (0..1000) -> compare value (0 or minTicks..maxTicks)
static inline uint32_t speedToTicks(uint32_t mag) {
  if (mag == 0) return 0;
  uint32_t lo = minTicks, hi = maxTicks;
  return lo + (hi - lo) * mag / 1000;
}

// Write the compare registers for both motors (call from ISR or under IrqLock)
static inline void applyOutputs() {
  int32_t sl = motL.cur_q8 / 256;  // truncate toward zero
  int32_t sr = motR.cur_q8 / 256;
  if (motL.invert) sl = -sl;
  if (motR.invert) sr = -sr;

  uint32_t dl = speedToTicks(sl >= 0 ? sl : -sl);
  uint32_t dr = speedToTicks(sr >= 0 ? sr : -sr);

  // One half-bridge PWMs, the other is held low -> off-time = low-side brake (slow decay).
  // CCR preload is on, so all four values latch together at the next update event.
  if (sl >= 0) { TIM3->CCR1 = dl; TIM3->CCR2 = 0; } else { TIM3->CCR1 = 0; TIM3->CCR2 = dl; }
  if (sr >= 0) { TIM3->CCR3 = dr; TIM3->CCR4 = 0; } else { TIM3->CCR3 = 0; TIM3->CCR4 = dr; }
}

// Linear (trapezoidal) ramp of one motor toward its target
static inline void rampMotor(Motor &m, int32_t accel, int32_t decel) {
  int32_t prev = m.cur_q8;
  int32_t cur = prev;
  int32_t tgt = (int32_t)m.target << 8;
  if (cur == tgt) return;

  // Moving toward zero (|speed| shrinks) uses decel, away from zero uses accel.
  // A reversal (+500 -> -500) therefore decelerates to 0, then accelerates the other way.
  bool towardZero = (cur > 0 && tgt < cur) || (cur < 0 && tgt > cur);
  int32_t step = towardZero ? decel : accel;

  if (cur < tgt) { cur += step; if (cur > tgt) cur = tgt; }
  else           { cur -= step; if (cur < tgt) cur = tgt; }

  // Do not overshoot zero with the decel step: stop exactly at 0 for one tick
  if (towardZero && ((prev > 0 && cur < 0) || (prev < 0 && cur > 0))) cur = 0;

  m.cur_q8 = cur;
}

// ---------------------------------------------------------------------------
// Control tick (1 kHz, TIM2 update interrupt)
// ---------------------------------------------------------------------------

static void controlTick() {
  uint32_t now = ++tickCount;

  // Failsafe: host silent -> smooth stop with the decel ramp
  if (timeoutTicks && !failsafe && (now - lastCmdTick) > timeoutTicks) {
    failsafe = true;
    motL.target = 0;
    motR.target = 0;
  }

  int32_t a = accelStepQ8, d = decelStepQ8;
  rampMotor(motL, a, d);
  rampMotor(motR, a, d);
  applyOutputs();
}

// ---------------------------------------------------------------------------
// Hardware setup
// ---------------------------------------------------------------------------

static void setDutyLimits(uint8_t lo, uint8_t hi) {
  uint32_t p = pwmPeriod;
  uint32_t tlo = dutyToTicks(lo, p), thi = dutyToTicks(hi, p);
  IrqLock lock;
  minDuty = lo; maxDuty = hi;
  minTicks = tlo; maxTicks = thi;
}

static void setupPwm() {
  pwmTimer = new HardwareTimer(TIM3);
  pwmTimer->setMode(1, TIMER_OUTPUT_COMPARE_PWM1, PIN_L_RPWM);
  pwmTimer->setMode(2, TIMER_OUTPUT_COMPARE_PWM1, PIN_L_LPWM);
  pwmTimer->setMode(3, TIMER_OUTPUT_COMPARE_PWM1, PIN_R_RPWM);
  pwmTimer->setMode(4, TIMER_OUTPUT_COMPARE_PWM1, PIN_R_LPWM);
  pwmTimer->setOverflow(PWM_FREQ_HZ, HERTZ_FORMAT);   // 72 MHz / 20 kHz -> ARR = 3599
  for (uint32_t ch = 1; ch <= 4; ch++) pwmTimer->setCaptureCompare(ch, 0, TICK_COMPARE_FORMAT);
  pwmTimer->resume();

  // Make sure compare and auto-reload preload are on: values written in the ISR
  // take effect together at the next PWM period, no half-updated reversal.
  TIM3->CCMR1 |= TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE;
  TIM3->CCMR2 |= TIM_CCMR2_OC3PE | TIM_CCMR2_OC4PE;
  TIM3->CR1   |= TIM_CR1_ARPE;

  pwmPeriod = TIM3->ARR + 1;
  setDutyLimits(DEFAULT_MIN_DUTY, DEFAULT_MAX_DUTY);
}

static void setupControlTick() {
  tickTimer = new HardwareTimer(TIM2);
  tickTimer->setOverflow(CONTROL_HZ, HERTZ_FORMAT);
  tickTimer->attachInterrupt(controlTick);
  tickTimer->resume();
}

// ---------------------------------------------------------------------------
// Battery voltage and current: INA226 on I2C1, polled from loop()
// ---------------------------------------------------------------------------

static const uint8_t INA_REG_CONFIG = 0x00;
static const uint8_t INA_REG_SHUNT  = 0x01;       // signed, 2.5 uV per LSB
static const uint8_t INA_REG_BUS    = 0x02;       // 1.25 mV per LSB
static const uint8_t INA_REG_MASK   = 0x06;
static const uint8_t INA_REG_MFR_ID = 0xFE;
static const uint8_t INA_REG_DIE_ID = 0xFF;
static const uint16_t INA_CVRF      = 1U << 3;    // conversion ready, cleared by reading the register
static const int16_t  INA_SHUNT_FULL = 32760;     // at the limit of the range: real current is higher

static uint16_t batK = BAT_K_NOMINAL;
static bool     inaPresent;
static uint32_t inaPollMs;             // last poll or search
static uint32_t inaDataMs;             // last good voltage/current pair
static int32_t  batFiltQ4;             // filtered mV << 4
static uint16_t batLastBlockMv;        // last unfiltered value, mV
static int32_t  curFiltQ4;             // filtered mA << 4, > 0 = discharge
static int32_t  curLastBlockMa;        // last unfiltered value, mA
static bool     curOver;               // last value is at the limit of the measuring range
static bool     batValid;              // voltage and current are both valid

// >5 % off nominal is a wiring problem, not calibration (INA226 gain error is ~0.1 %)
static bool batKInRange(uint32_t k) {
  return k >= BAT_K_NOMINAL * 95UL / 100 && k <= BAT_K_NOMINAL * 105UL / 100;
}

static bool inaRead(uint8_t reg, uint16_t &value) {
  Wire.beginTransmission(INA_I2C_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;      // repeated start
  if (Wire.requestFrom(INA_I2C_ADDR, (uint8_t)2) != 2) return false;
  uint8_t hi = (uint8_t)Wire.read();                       // MSB first
  uint8_t lo = (uint8_t)Wire.read();
  value = (uint16_t)((hi << 8) | lo);
  return true;
}

static bool inaWrite(uint8_t reg, uint16_t value) {
  Wire.beginTransmission(INA_I2C_ADDR);
  Wire.write(reg);
  Wire.write((uint8_t)(value >> 8));
  Wire.write((uint8_t)value);
  return Wire.endTransmission() == 0;
}

// Find and configure the module. The ID check rejects an INA219: same address, other registers.
static void inaBegin() {
  uint16_t mfr, die;
  inaPresent = inaRead(INA_REG_MFR_ID, mfr) && mfr == 0x5449 &&
               inaRead(INA_REG_DIE_ID, die) && (die & 0xFFF0) == 0x2260 &&
               inaWrite(INA_REG_CONFIG, INA_CONFIG);
  inaPollMs = inaDataMs = millis();
}

static void batterySample(uint16_t bus, int16_t shunt) {
  uint16_t mv = (uint16_t)(((uint32_t)bus * batK + 5000) / 10000);
  int32_t ma = (int32_t)shunt * 2500 / INA_SHUNT_UOHM;
  batLastBlockMv = mv;
  curLastBlockMa = ma;
  curOver = shunt >= INA_SHUNT_FULL || shunt <= -INA_SHUNT_FULL;
  int32_t v = (int32_t)mv * 16, i = ma * 16;
  if (!batValid) {
    batFiltQ4 = v;
    curFiltQ4 = i;
    batValid = true;
  } else {
    batFiltQ4 += (v - batFiltQ4) >> BAT_FILTER_SHIFT;
    curFiltQ4 += (i - curFiltQ4) >> BAT_FILTER_SHIFT;
  }
}

// Call often from loop(): one short register read per INA_POLL_MS, plus two when data is ready.
// The module may be missing, or connected later: it is searched for every INA_PROBE_MS.
static void pollBattery() {
  uint32_t now = millis();
  if (!inaPresent) {
    if (now - inaPollMs >= INA_PROBE_MS) inaBegin();
    return;
  }
  if (now - inaPollMs < INA_POLL_MS) return;
  inaPollMs = now;

  uint16_t mask, bus, shunt;
  if (inaRead(INA_REG_MASK, mask) && (mask & INA_CVRF) &&
      inaRead(INA_REG_BUS, bus) && inaRead(INA_REG_SHUNT, shunt)) {
    batterySample(bus, (int16_t)shunt);
    inaDataMs = now;
  } else if (now - inaDataMs >= INA_LOST_MS) {
    batValid = false;
    inaPresent = false;
  }
}

static uint16_t batteryMv() {
  return (uint16_t)((batFiltQ4 + 8) >> 4);
}

static int32_t batteryMa() {
  return (curFiltQ4 + 8) >> 4;
}

// ---------------------------------------------------------------------------
// Persistent settings: MB85RC256V FRAM on I2C1
// ---------------------------------------------------------------------------
// FRAM writes complete at bus speed: no page buffer, no write delay, no wear to manage.
// One record at FRAM_REC_ADDR: magic + version + size + fields + CRC-16. Anything that does not
// validate (blank chip, older layout, torn write) is ignored and the compiled-in defaults are used.
// All accesses happen from loop()/setup(), the same context as the OLED, so the bus needs no lock.

static const uint32_t SETTINGS_MAGIC   = 0x454C4157;   // bytes "WALE" in FRAM (little endian)
static const uint8_t  SETTINGS_VERSION = 2;
static const uint8_t  SETTINGS_VERSION_ADC = 1;        // fw 0.4: same layout, batK of the old ADC divider

struct __attribute__((packed)) Settings {
  uint32_t magic;
  uint8_t  version;
  uint8_t  size;        // sizeof(Settings), guards against layout changes without a version bump
  uint16_t batK;        // battery scale, 0.1 uV per INA226 bus voltage LSB
  uint16_t accel;       // A, permille per second
  uint16_t decel;
  uint8_t  minDuty;     // D, 0..255
  uint8_t  maxDuty;
  uint16_t timeoutMs;   // T, 0 = failsafe off
  uint16_t crc;         // CRC-16/CCITT-FALSE over all bytes above
};
// Wire's TX buffer is 32 bytes: 2 address bytes + record must fit in one transaction
static_assert(sizeof(Settings) + 2 <= 32, "settings record too large for one I2C write");

static Settings stored;           // what is (or should be) in FRAM
static bool framPresent;          // chip acknowledged its address
static bool recordValid;          // FRAM holds a valid record (read at boot or written since)

static uint16_t crc16(const uint8_t *d, size_t n) {
  uint16_t crc = 0xFFFF;
  while (n--) {
    crc ^= (uint16_t)(*d++) << 8;
    for (uint8_t i = 0; i < 8; i++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

static uint16_t settingsCrc(const Settings &st) {
  return crc16(reinterpret_cast<const uint8_t *>(&st), offsetof(Settings, crc));
}

static bool i2cProbe(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

static bool framRead(uint16_t mem, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(FRAM_I2C_ADDR);
  Wire.write((uint8_t)(mem >> 8));
  Wire.write((uint8_t)mem);
  if (Wire.endTransmission(false) != 0) return false;      // repeated start
  if (Wire.requestFrom(FRAM_I2C_ADDR, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = (uint8_t)Wire.read();
  return true;
}

static bool framWrite(uint16_t mem, const uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(FRAM_I2C_ADDR);
  Wire.write((uint8_t)(mem >> 8));
  Wire.write((uint8_t)mem);
  Wire.write(buf, n);
  return Wire.endTransmission() == 0;
}

// Same limits as the B CAL / A / D / T commands
static bool settingsValid(const Settings &st) {
  if (st.magic != SETTINGS_MAGIC || st.size != sizeof(Settings)) return false;
  if (st.version != SETTINGS_VERSION && st.version != SETTINGS_VERSION_ADC) return false;
  if (st.crc != settingsCrc(st)) return false;
  if (st.version == SETTINGS_VERSION && !batKInRange(st.batK)) return false;
  if (st.accel < 1 || st.accel > 20000 || st.decel < 1 || st.decel > 20000) return false;
  if (st.minDuty >= st.maxDuty) return false;
  if (st.timeoutMs != 0 && (st.timeoutMs < 50 || st.timeoutMs > 30000)) return false;
  return true;
}

static void settingsDefaults(Settings &st) {
  memset(&st, 0, sizeof(st));
  st.magic     = SETTINGS_MAGIC;
  st.version   = SETTINGS_VERSION;
  st.size      = sizeof(Settings);
  st.batK      = BAT_K_NOMINAL;
  st.accel     = DEFAULT_ACCEL;
  st.decel     = DEFAULT_DECEL;
  st.minDuty   = DEFAULT_MIN_DUTY;
  st.maxDuty   = DEFAULT_MAX_DUTY;
  st.timeoutMs = DEFAULT_TIMEOUT_MS;
}

// Read the record at boot; on any problem `stored` keeps the defaults
static void loadSettings() {
  settingsDefaults(stored);
  framPresent = i2cProbe(FRAM_I2C_ADDR);
  if (!framPresent) return;
  Settings st;
  if (framRead(FRAM_REC_ADDR, reinterpret_cast<uint8_t *>(&st), sizeof(st)) && settingsValid(st)) {
    stored = st;
    if (st.version == SETTINGS_VERSION_ADC) {   // keep A / D / T, drop the divider calibration
      stored.version = SETTINGS_VERSION;
      stored.batK = BAT_K_NOMINAL;
    }
    recordValid = true;
  }
}

// Write `stored` and read it back. Well under 1 ms at 400 kHz, fine while the motors run.
static bool saveSettings() {
  if (!framPresent) framPresent = i2cProbe(FRAM_I2C_ADDR);   // connected after boot
  if (!framPresent) return false;
  stored.crc = settingsCrc(stored);
  Settings check;
  bool ok = framWrite(FRAM_REC_ADDR, reinterpret_cast<const uint8_t *>(&stored), sizeof(stored)) &&
            framRead(FRAM_REC_ADDR, reinterpret_cast<uint8_t *>(&check), sizeof(check)) &&
            memcmp(&check, &stored, sizeof(check)) == 0;
  if (ok) recordValid = true;
  else    framPresent = i2cProbe(FRAM_I2C_ADDR);
  return ok;
}

static void setupI2c() {
  Wire.setSCL(I2C_SCL_PIN);
  Wire.setSDA(I2C_SDA_PIN);
  Wire.begin();
  Wire.setClock(400000);               // FRAM: up to 1 MHz, SH1107 and INA226: 400 kHz
}

// ---------------------------------------------------------------------------
// Protocol
// ---------------------------------------------------------------------------

static const uint8_t CMD_LINE_MAX = 40;

static void reply(const char *s) { Serial.println(s); }

static void sendBoot() { Serial.println("EV BOOT tank_fw " FW_VERSION); }

// Parse one signed integer, advancing p. Returns false if no number is present.
static bool parseLong(char *&p, long &out) {
  while (*p == ' ' || *p == '\t') p++;
  char *end;
  out = strtol(p, &end, 10);
  if (end == p) return false;
  p = end;
  return true;
}

// True if only whitespace remains
static bool atEnd(char *p) {
  while (*p == ' ' || *p == '\t') p++;
  return *p == '\0';
}

// Match a keyword (followed by space or end), advancing p on success
static bool parseWord(char *&p, const char *word) {
  while (*p == ' ' || *p == '\t') p++;
  size_t n = strlen(word);
  if (strncmp(p, word, n) != 0) return false;
  if (p[n] != '\0' && p[n] != ' ' && p[n] != '\t') return false;
  p += n;
  return true;
}

static void handleBattery(char *p) {
  if (atEnd(p)) {                        // B -> BAT <filtered_mV> <last_block_mV>
    if (!batValid) { reply("ERR NODATA"); return; }
    Serial.print("BAT ");
    Serial.print(batteryMv()); Serial.print(' ');
    Serial.println(batLastBlockMv);
    return;
  }

  long mv;
  if (parseWord(p, "CAL")) {             // B CAL <actual_mV> : calibrate against a multimeter
    if (!parseLong(p, mv) || !atEnd(p)) { reply("ERR ARGS"); return; }
    if (mv < 5000 || mv > 20000) { reply("ERR RANGE"); return; }
    if (!batValid) { reply("ERR NODATA"); return; }
    uint16_t measured = batteryMv();
    if (measured < 1000) { reply("ERR NODATA"); return; }   // battery side not connected
    uint32_t newK = ((uint32_t)batK * (uint32_t)mv + measured / 2) / measured;
    if (!batKInRange(newK)) {
      reply("ERR RANGE");                // wiring or multimeter problem, see batKInRange()
      return;
    }
    batK = (uint16_t)newK;
    batFiltQ4 = (int32_t)mv << 4;        // re-seed filter in the new scale
    stored.batK = batK;                  // applied in RAM even if the FRAM write fails
    reply(saveSettings() ? "OK" : "ERR FRAM");
    return;
  }

  if (parseWord(p, "RST")) {             // B RST : back to nominal
    if (!atEnd(p)) { reply("ERR ARGS"); return; }
    batK = BAT_K_NOMINAL;
    batValid = false;
    stored.batK = batK;
    reply(saveSettings() ? "OK" : "ERR FRAM");
    return;
  }

  if (parseWord(p, "SCL")) {             // B SCL : current and nominal K, for diagnostics
    if (!atEnd(p)) { reply("ERR ARGS"); return; }
    Serial.print("BSCL ");
    Serial.print(batK); Serial.print(' ');
    Serial.println(BAT_K_NOMINAL);
    return;
  }

  reply("ERR ARGS");
}

static void sendCurrent() {              // I -> CUR <filtered_mA> <last_block_mA> <over>
  if (!batValid) { reply("ERR NODATA"); return; }
  Serial.print("CUR ");
  Serial.print((long)batteryMa()); Serial.print(' ');
  Serial.print((long)curLastBlockMa); Serial.print(' ');
  Serial.println(curOver ? 1 : 0);
}

static void touchHost() {
  IrqLock lock;
  lastCmdTick = tickCount;
}

static void sendStatus() {
  int16_t tl, tr; int32_t cl, cr; bool fs;
  {
    IrqLock lock;
    tl = motL.target; tr = motR.target;
    cl = motL.cur_q8; cr = motR.cur_q8;
    fs = failsafe;
  }
  Serial.print("ST ");
  Serial.print(tl); Serial.print(' ');
  Serial.print(tr); Serial.print(' ');
  Serial.print((int)(cl / 256)); Serial.print(' ');
  Serial.print((int)(cr / 256)); Serial.print(' ');
  Serial.println(fs ? 1 : 0);
}

static void sendConfig() {
  Serial.print("CFG ");
  Serial.print(cfgAccel);   Serial.print(' ');
  Serial.print(cfgDecel);   Serial.print(' ');
  Serial.print(minDuty);    Serial.print(' ');
  Serial.print(maxDuty);    Serial.print(' ');
  Serial.println(cfgTimeout);
}

// Make the A / D / T values in `stored` the running configuration
static void applyMotionSettings() {
  cfgAccel = stored.accel; cfgDecel = stored.decel; cfgTimeout = stored.timeoutMs;
  int32_t sa = rateToStepQ8(cfgAccel), sd = rateToStepQ8(cfgDecel);
  uint32_t t = (uint32_t)cfgTimeout * CONTROL_HZ / 1000;
  {
    IrqLock lock;
    accelStepQ8 = sa; decelStepQ8 = sd;
    timeoutTicks = t;
    lastCmdTick = tickCount;
  }
  setDutyLimits(stored.minDuty, stored.maxDuty);
}

static void handleSave(char *p) {
  if (parseWord(p, "RST")) {             // W RST : A / D / T back to defaults, then save
    if (!atEnd(p)) { reply("ERR ARGS"); return; }
    Settings def;
    settingsDefaults(def);
    stored.accel = def.accel; stored.decel = def.decel;
    stored.minDuty = def.minDuty; stored.maxDuty = def.maxDuty;
    stored.timeoutMs = def.timeoutMs;
    applyMotionSettings();
  } else if (atEnd(p)) {                 // W : save the current A / D / T
    stored.accel = cfgAccel; stored.decel = cfgDecel;
    stored.minDuty = minDuty; stored.maxDuty = maxDuty;
    stored.timeoutMs = cfgTimeout;
  } else {
    reply("ERR ARGS");
    return;
  }
  reply(saveSettings() ? "OK" : "ERR FRAM");
}

static void handleLine(char *line) {
  char cmd = line[0];
  char *p = line + 1;
  long a, b;

  switch (cmd) {
    case 'M': {  // M <left> <right> : ramped target speeds, -1000..1000
      if (!parseLong(p, a) || !parseLong(p, b) || !atEnd(p)) { reply("ERR ARGS"); return; }
      if (a < -SPEED_MAX || a > SPEED_MAX || b < -SPEED_MAX || b > SPEED_MAX) { reply("ERR RANGE"); return; }
      {
        IrqLock lock;
        motL.target = (int16_t)a;
        motR.target = (int16_t)b;
        failsafe = false;
      }
      touchHost();
      reply("OK");
      return;
    }

    case 'S':  // smooth stop
      if (!atEnd(p)) { reply("ERR ARGS"); return; }
      {
        IrqLock lock;
        motL.target = 0; motR.target = 0;
      }
      touchHost();
      reply("OK");
      return;

    case 'X':  // emergency stop: zero speed immediately, both motors braked
      if (!atEnd(p)) { reply("ERR ARGS"); return; }
      {
        IrqLock lock;
        motL.target = 0; motR.target = 0;
        motL.cur_q8 = 0; motR.cur_q8 = 0;
        applyOutputs();
      }
      touchHost();
      reply("OK");
      return;

    case 'A': {  // A <accel> <decel> : permille per second, 1..20000
      if (!parseLong(p, a) || !parseLong(p, b) || !atEnd(p)) { reply("ERR ARGS"); return; }
      if (a < 1 || a > 20000 || b < 1 || b > 20000) { reply("ERR RANGE"); return; }
      cfgAccel = (uint16_t)a; cfgDecel = (uint16_t)b;
      int32_t sa = rateToStepQ8(cfgAccel), sd = rateToStepQ8(cfgDecel);
      {
        IrqLock lock;
        accelStepQ8 = sa; decelStepQ8 = sd;
      }
      touchHost();
      reply("OK");
      return;
    }

    case 'D': {  // D <min> <max> : duty limits 0..255, min < max
      if (!parseLong(p, a) || !parseLong(p, b) || !atEnd(p)) { reply("ERR ARGS"); return; }
      if (a < 0 || b > 255 || a >= b) { reply("ERR RANGE"); return; }
      setDutyLimits((uint8_t)a, (uint8_t)b);
      touchHost();
      reply("OK");
      return;
    }

    case 'T': {  // T <ms> : failsafe timeout, 0 = off, else 50..30000
      if (!parseLong(p, a) || !atEnd(p)) { reply("ERR ARGS"); return; }
      if (a != 0 && (a < 50 || a > 30000)) { reply("ERR RANGE"); return; }
      cfgTimeout = (uint16_t)a;
      uint32_t t = (uint32_t)cfgTimeout * CONTROL_HZ / 1000;
      {
        IrqLock lock;
        timeoutTicks = t;
        lastCmdTick = tickCount;
      }
      reply("OK");
      return;
    }

    case 'Q':  // status
      if (!atEnd(p)) { reply("ERR ARGS"); return; }
      touchHost();
      sendStatus();
      return;

    case 'C':  // config
      if (!atEnd(p)) { reply("ERR ARGS"); return; }
      touchHost();
      sendConfig();
      return;

    case 'P':  // ping / keepalive
      if (!atEnd(p)) { reply("ERR ARGS"); return; }
      touchHost();
      reply("PONG");
      return;

    case 'B':  // battery: B | B CAL <mV> | B RST | B SCL
      touchHost();
      handleBattery(p);
      return;

    case 'I':  // battery current
      if (!atEnd(p)) { reply("ERR ARGS"); return; }
      touchHost();
      sendCurrent();
      return;

    case 'W':  // save settings: W | W RST
      touchHost();
      handleSave(p);
      return;

    case 'F':  // storage state: FRAM <present> <record_valid>
      if (!atEnd(p)) { reply("ERR ARGS"); return; }
      touchHost();
      framPresent = i2cProbe(FRAM_I2C_ADDR);
      Serial.print("FRAM ");
      Serial.print(framPresent ? 1 : 0); Serial.print(' ');
      Serial.println(recordValid ? 1 : 0);
      return;

    case 'V':
      if (!atEnd(p)) { reply("ERR ARGS"); return; }
      touchHost();
      reply("VER tank_fw " FW_VERSION);
      return;

    default:
      reply("ERR CMD");
      return;
  }
}

static void pollSerial() {
  static char buf[CMD_LINE_MAX];
  static uint8_t len = 0;
  static bool overflow = false;

  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (overflow)      reply("ERR LEN");
      else if (len > 0) { buf[len] = '\0'; handleLine(buf); }
      len = 0;
      overflow = false;
      continue;
    }
    if (len < CMD_LINE_MAX - 1) buf[len++] = c;
    else overflow = true;
  }
}


// ---------------------------------------------------------------------------
// OLED status screen
// ---------------------------------------------------------------------------

// The SEEED variant has column offset 0, which the GME128128 panel needs. The plain
// U8G2_SH1107_128X128 starts at column 96 and shows the picture shifted sideways.
static U8G2_SH1107_SEEED_128X128_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);
static const uint8_t OLED_ROWS = 16;   // 8-pixel tile rows
static bool    oledPresent;
static uint8_t oledRow = OLED_ROWS;    // next tile row to send, OLED_ROWS = frame complete
static uint32_t oledFrameMs;

// I2C is already up (setupI2c())
static void setupOled() {
  uint8_t addr = 0;
  if (i2cProbe(0x3C))      addr = 0x3C;
  else if (i2cProbe(0x3D)) addr = 0x3D;
  if (!addr) return;

  oled.setI2CAddress(addr << 1);       // U8g2 expects the 8-bit address
  oled.setBusClock(400000);
  oled.begin();
  oled.setContrast(OLED_CONTRAST);
  oledPresent = true;
}

static void drawRight(int y, const char *str) {
  oled.drawStr(128 - oled.getStrWidth(str), y, str);
}

// One track, 27 px high: label and current speed, below them a full-width bar filled from the
// center for the current speed, with a marker above it for the target
static void drawTrack(int y, const char *label, int cur, int tgt) {
  const int w = 127, h = 10, cx = w / 2, half = w / 2 - 1, by = y + 14;
  char s[12];
  oled.drawStr(0, y + 9, label);
  snprintf(s, sizeof(s), "%+d", cur);
  drawRight(y + 9, s);
  oled.drawFrame(0, by, w, h);
  int len = cur * half / SPEED_MAX;
  if (len > 0)      oled.drawBox(cx, by + 2, len, h - 4);
  else if (len < 0) oled.drawBox(cx + len, by + 2, -len, h - 4);
  oled.drawVLine(cx, by - 1, h + 2);                         // zero mark
  int tx = cx + tgt * half / SPEED_MAX;
  oled.drawBox(tx - 1, by - 3, 3, 3);                        // target marker above the bar
}

static void drawStatus() {
  int16_t tl, tr; int32_t cl, cr; bool fs; uint32_t sinceCmd;
  {
    IrqLock lock;
    tl = motL.target; tr = motR.target;
    cl = motL.cur_q8 / 256; cr = motR.cur_q8 / 256;
    fs = failsafe;
    sinceCmd = tickCount - lastCmdTick;
  }
  char s[16];

  oled.clearBuffer();
  oled.setFont(u8g2_font_6x10_tf);
  oled.drawStr(0, 8, "fw " FW_VERSION);
  drawRight(8, fs ? "FAILSAFE" : (sinceCmd < LINK_TIMEOUT_MS ? "LINK" : "NO HOST"));
  oled.drawHLine(0, 11, 128);

  // Battery voltage, big
  if (batValid) {
    unsigned cv = (batteryMv() + 5) / 10;                      // centivolts, rounded
    snprintf(s, sizeof(s), "%u.%02u", cv / 100, cv % 100);
  } else {
    snprintf(s, sizeof(s), "--.--");
  }
  oled.setFont(u8g2_font_logisoso28_tn);
  oled.drawStr(0, 44, s);
  int x = oled.getStrWidth(s) + 4;
  oled.setFont(u8g2_font_logisoso16_tr);
  oled.drawStr(x, 44, "V");

  // Battery current and power
  if (batValid) {
    int32_t ma = batteryMa();
    unsigned long mag = ma < 0 ? -ma : ma;
    unsigned long ca = (mag + 5) / 10;                         // centiamps, rounded
    unsigned long w = (mag * batteryMv() / 1000 + 500) / 1000;
    snprintf(s, sizeof(s), "%s%lu.%02luA%s", ma < 0 ? "-" : "", ca / 100, ca % 100,
             curOver ? "!" : "");                              // ! = above the measuring range
    oled.drawStr(0, 66, s);
    snprintf(s, sizeof(s), "%luW", w);
    drawRight(66, s);
  } else {
    oled.drawStr(0, 66, "--.--A");
  }
  oled.drawHLine(0, 71, 128);

  oled.setFont(u8g2_font_6x10_tf);
  drawTrack(74, "L", (int)cl, tl);
  drawTrack(101, "R", (int)cr, tr);
}

// Draw a frame every OLED_FRAME_MS, then send it one 8-pixel row per call (~3 ms each)
// so loop() never blocks for the ~50 ms a full-frame transfer takes.
static void pollOled() {
  if (!oledPresent) return;
  uint32_t now = millis();
  if (oledRow >= OLED_ROWS) {
    if (now - oledFrameMs < OLED_FRAME_MS) return;
    oledFrameMs = now;
    drawStatus();
    oledRow = 0;
  }
  oled.updateDisplayArea(0, oledRow, 16, 1);
  oledRow++;
}

// ---------------------------------------------------------------------------
// Status LED: short blink per second when OK, fast blink in failsafe
// ---------------------------------------------------------------------------

static void pollLed() {
  uint32_t now = millis();
  bool on = failsafe ? ((now / 100) & 1) : ((now % 1000) < 50);
  digitalWrite(STATUS_LED_PIN, on ? LOW : HIGH);
}

// ---------------------------------------------------------------------------
// Fault indication: LED on PC13 lit steadily = HardFault (bad memory access, etc.).
// Plain register access, works without the serial port/OLED. (Error_Handler() cannot be hooked the
// same way: release builds define it as an inline endless loop via -DNDEBUG.)
// ---------------------------------------------------------------------------

static void faultLedInit() {
  RCC->APB2ENR |= RCC_APB2ENR_IOPCEN;
  GPIOC->CRH = (GPIOC->CRH & ~(0xFUL << 20)) | (0x2UL << 20);   // PC13 push-pull output, 2 MHz
}

extern "C" void HardFault_Handler(void) {
  faultLedInit();
  GPIOC->BRR = GPIO_BRR_BR13;    // active low -> on
  for (;;) {}
}

// ---------------------------------------------------------------------------

void setup() {
  // Drivers disabled while timers are being configured
  pinMode(PIN_EN_LEFT, OUTPUT);
  pinMode(PIN_EN_RIGHT, OUTPUT);
  digitalWrite(PIN_EN_LEFT, LOW);
  digitalWrite(PIN_EN_RIGHT, LOW);
  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, HIGH);

  accelStepQ8  = rateToStepQ8(DEFAULT_ACCEL);
  decelStepQ8  = rateToStepQ8(DEFAULT_DECEL);
  timeoutTicks = (uint32_t)DEFAULT_TIMEOUT_MS * CONTROL_HZ / 1000;

  setupPwm();
  setupI2c();
  loadSettings();                      // FRAM record, or defaults
  batK = stored.batK;
  applyMotionSettings();
  inaBegin();
  setupControlTick();

  // Enable both half-bridges; with 0% duty both low-sides are on -> motors braked
  digitalWrite(PIN_EN_LEFT, HIGH);
  digitalWrite(PIN_EN_RIGHT, HIGH);

  Serial.begin(SERIAL_BAUD);
  setupOled();
  touchHost();
  sendBoot();
  if (!framPresent) reply("EV NOFRAM");
  if (!inaPresent) reply("EV NOINA");
}

void loop() {
  pollSerial();
  pollBattery();
  pollOled();
  pollLed();

  // Report failsafe transitions (the ISR only sets the flag)
  static bool fsReported = false;
  bool fs = failsafe;
  if (fs && !fsReported) reply("EV FAILSAFE");
  fsReported = fs;
}
