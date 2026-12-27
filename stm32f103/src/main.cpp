// wall_e STM32 firmware — tracked chassis motor controller
// Board  : Blue Pill, STM32F103C8T6 (72 MHz), STM32duino core
// Drivers: 2x BTS7960 (IBT-2), motors: 2x GB37-3540 (no encoders)
// Host   : Raspberry Pi over USART1 (PA9 TX, PA10 RX), 115200 8N1,
//          line-based ASCII protocol (see docs/protocol.md). The board's USB is not used.
// Display: SH1107 128x128 1.5" I2C status screen, GME128128-01-IIC (optional, auto-detected)
// Battery: INA226 I2C voltage + current monitor (addr 0x40) on the same bus
// Compass: HMC5883L module on the same bus (QMC5883L / QMC5883P clones are detected too)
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
//   PB1  TIM3_CH4  RIGHT LPWM        PB6/PB7  I2C1 SCL/SDA (OLED, FRAM, INA226, compass)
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
//   - EV NOMAG follows EV BOOT when no compass chip answers (H gives ERR NODATA).

#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define FW_VERSION "0.8.2"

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
static const uint32_t I2C_SCL_PIN  = PB6;         // I2C1: OLED + FRAM + INA226 + compass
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

// Below this there is no battery: a 4S LiFePO4 BMS cuts off earlier. When the board is powered from
// the programmer alone, a few volts can leak to the battery line through the other modules.
static const uint16_t BAT_PRESENT_MV   = 8000;

// State of charge: ampere-hours counted with the INA226. LiFePO4 voltage is flat for most of the
// discharge, so voltage only marks the two ends. Thresholds are for 4 cells.
static const uint16_t CHG_CAP_ADDR     = 0x0080;  // capacity record in FRAM
static const uint16_t CHG_CNT_ADDR     = 0x00A0;  // counter records, two alternating slots
static const uint16_t CHG_SLOT_SIZE    = 0x0020;
static const uint32_t CHG_SAVE_MS      = 10000;   // how often the counter is stored
static const uint16_t CHG_FULL_MV      = 14200;   // reached only on the charger -> 100 %
// The battery is taken out for charging, so a charge shows only as a higher voltage at power-up.
// Both readings are taken at a light load that lasted CHG_REST_MS.
static const uint16_t CHG_REST_ADDR    = 0x00E0;  // last such voltage before power-off, in FRAM
static const uint32_t CHG_REST_MS      = 5000;
static const uint16_t CHG_REST_FULL_MV = 13500;   // at power-up this alone means a full charge -> 100 %
static const uint16_t CHG_RISE_FULL_MV = 13350;   // or this much ...
static const uint16_t CHG_RISE_MV      = 100;     // ... and this far above the voltage before power-off
static const uint16_t CHG_LOW_MV       = 12000;   // at a light load -> at most 10 % left
static const int32_t  CHG_LIGHT_MA     = 2000;
static const uint32_t CHG_HOLD_MS      = 10000;   // the full and low voltages must last this long

// Compass. Without a calibration the heading assumes the X arrow on the module points forward.
static const uint16_t MAG_REC_ADDR    = 0x0040;   // calibration record in FRAM, after the settings
static const uint32_t MAG_POLL_MS     = 50;       // how often to look for a finished measurement
static const uint32_t MAG_LOST_MS     = 1000;     // no data this long -> ERR NODATA, search again
static const uint32_t MAG_STUCK_MS    = 2000;     // identical raw values this long -> restart the chip
static const uint32_t MAG_PROBE_MS    = 1000;     // search period while the module is missing
static const uint32_t MAG_CAL_MS      = 30000;    // H CAL: turn the tank clockwise during this time
static const float    MAG_FILTER      = 0.25f;    // IIR alpha per measurement -> tau ~0.2 s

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

// ---------------------------------------------------------------------------
// State of charge: used capacity counted from the INA226 current
// ---------------------------------------------------------------------------
// The counter is stored alternately in two slots, the newer valid one is read at boot: power may go
// at any moment, a torn write then costs only the last CHG_SAVE_MS. Charge that does not pass
// through the INA226, or while the board is off, is not seen: see the voltage thresholds and B FULL.

static const uint32_t CHG_CAP_MAGIC = 0x50414357;  // bytes "WCAP" in FRAM
static const uint32_t CHG_CNT_MAGIC = 0x4E434357;  // bytes "WCCN"
static const uint32_t CHG_REST_MAGIC = 0x56524357; // bytes "WCRV"

struct __attribute__((packed)) ChargeCap {
  uint32_t magic;
  uint32_t capMah;       // 0 = not set
  uint16_t crc;
};

struct __attribute__((packed)) ChargeCount {
  uint32_t magic;
  uint16_t seq;
  int32_t  usedUah;      // taken out since full
  uint16_t crc;
};

struct __attribute__((packed)) ChargeRest {
  uint32_t magic;
  uint16_t mv;
  uint16_t crc;
};

static const int64_t MAMS_PER_UAH = 3600;          // mA * ms in 1 uAh
static const long    CHG_CAP_MIN = 100, CHG_CAP_MAX = 200000;   // mAh, B CAP limits

static uint32_t chgCapMah;             // 0 = not set
static bool     chgKnown;              // counter started from a known state
static int64_t  chgUsedMams;           // mA * ms since full
static int32_t  chgSavedUah;
static uint16_t chgSeq;
static uint32_t chgSaveMs;
static uint32_t chgDataMs;             // inaDataMs of the last sample counted
static bool     chgStarted;
static bool     chgRestDone;           // power-up voltage has been checked
static uint16_t chgRestMv;             // light-load voltage in FRAM, 0 = none
static uint32_t chgRestSaveMs;
static uint32_t chgLightMs;            // last time the load was not light
static uint32_t chgHighMs, chgLowMs;   // last time the voltage was not high / not low

template <typename T> static bool recordLoad(uint16_t addr, uint32_t magic, T &rec) {
  return framPresent && framRead(addr, reinterpret_cast<uint8_t *>(&rec), sizeof(rec)) &&
         rec.magic == magic && rec.crc == crc16(reinterpret_cast<const uint8_t *>(&rec), offsetof(T, crc));
}

template <typename T> static bool recordSave(uint16_t addr, T &rec) {
  static_assert(sizeof(T) + 2 <= 32, "record too large for one I2C write");
  if (!framPresent) framPresent = i2cProbe(FRAM_I2C_ADDR);
  if (!framPresent) return false;
  rec.crc = crc16(reinterpret_cast<const uint8_t *>(&rec), offsetof(T, crc));
  T check;
  return framWrite(addr, reinterpret_cast<const uint8_t *>(&rec), sizeof(rec)) &&
         framRead(addr, reinterpret_cast<uint8_t *>(&check), sizeof(check)) &&
         memcmp(&check, &rec, sizeof(check)) == 0;
}

static void chargeLoad() {
  ChargeCap cap;
  if (recordLoad(CHG_CAP_ADDR, CHG_CAP_MAGIC, cap) && cap.capMah <= (uint32_t)CHG_CAP_MAX) chgCapMah = cap.capMah;
  ChargeRest rest;
  if (recordLoad(CHG_REST_ADDR, CHG_REST_MAGIC, rest) && rest.mv >= BAT_PRESENT_MV) chgRestMv = rest.mv;
  for (uint8_t slot = 0; slot < 2; slot++) {
    ChargeCount c;
    if (!recordLoad(CHG_CNT_ADDR + slot * CHG_SLOT_SIZE, CHG_CNT_MAGIC, c)) continue;
    if (chgKnown && (int16_t)(c.seq - chgSeq) <= 0) continue;
    chgKnown = true;
    chgSeq = c.seq;
    chgSavedUah = c.usedUah;
    chgUsedMams = (int64_t)c.usedUah * MAMS_PER_UAH;
  }
}

static void chargeSaveRest(uint16_t mv) {
  ChargeRest rest;
  rest.magic = CHG_REST_MAGIC;
  rest.mv = chgRestMv = mv;
  chgRestSaveMs = millis();
  recordSave(CHG_REST_ADDR, rest);
}

static bool chargeSaveCount() {
  ChargeCount c;
  c.magic = CHG_CNT_MAGIC;
  c.seq = ++chgSeq;
  c.usedUah = (int32_t)(chgUsedMams / MAMS_PER_UAH);
  chgSavedUah = c.usedUah;
  chgSaveMs = millis();
  return recordSave(CHG_CNT_ADDR + (chgSeq & 1) * CHG_SLOT_SIZE, c);
}

static bool chargeSetFull() {
  bool changed = !chgKnown || chgUsedMams != 0;
  chgKnown = true;
  chgUsedMams = 0;
  return !changed || chargeSaveCount();
}

static bool chargeSetCapacity(uint32_t mah) {
  chgCapMah = mah;
  ChargeCap cap;
  cap.magic = CHG_CAP_MAGIC;
  cap.capMah = mah;
  return recordSave(CHG_CAP_ADDR, cap);
}

static bool batteryPresent() { return batValid && batteryMv() >= BAT_PRESENT_MV; }

static int32_t chargeUsedMah() { return (int32_t)(chgUsedMams / (MAMS_PER_UAH * 1000)); }

// 0..100, or -1 without a battery or while the capacity or the starting point is unknown
static int chargePercent() {
  if (!batteryPresent() || !chgCapMah || !chgKnown) return -1;
  int64_t cap = (int64_t)chgCapMah * 1000 * MAMS_PER_UAH;
  int64_t left = cap - chgUsedMams;
  if (left <= 0) return 0;
  return (int)((left * 100 + cap / 2) / cap);
}

// Call from loop() right after pollBattery()
static void pollCharge() {
  if (!batteryPresent()) {                                 // check the voltage again when it is back
    chgStarted = chgRestDone = false;
    return;
  }
  uint32_t now = millis();
  if (!chgStarted) {
    chgStarted = true;
    chgDataMs = inaDataMs;
    chgHighMs = chgLowMs = chgLightMs = now;
    return;
  }
  if (inaDataMs == chgDataMs) return;                      // no new sample
  int32_t mv = batteryMv(), ma = batteryMa();
  chgUsedMams += (int64_t)curLastBlockMa * (int32_t)(inaDataMs - chgDataMs);
  chgDataMs = inaDataMs;
  int64_t cap = (int64_t)chgCapMah * 1000 * MAMS_PER_UAH;
  if (chgUsedMams < 0) chgUsedMams = 0;
  if (cap && chgUsedMams > cap) chgUsedMams = cap;

  if (ma < 0 || ma > CHG_LIGHT_MA) {
    chgLightMs = now;
  } else if (now - chgLightMs >= CHG_REST_MS) {
    if (!chgRestDone) {                                    // once per connected battery
      chgRestDone = true;
      if (mv >= CHG_REST_FULL_MV || (chgRestMv && mv >= CHG_RISE_FULL_MV && mv - chgRestMv >= CHG_RISE_MV)) {
        chargeSetFull();
        Serial.println("EV CHARGED");
      }
      chargeSaveRest((uint16_t)mv);
    } else if (now - chgRestSaveMs >= CHG_SAVE_MS && abs(mv - chgRestMv) >= 10) {
      chargeSaveRest((uint16_t)mv);
    }
  }
  if (mv < CHG_FULL_MV) chgHighMs = now;
  else if (now - chgHighMs >= CHG_HOLD_MS) chargeSetFull();
  if (mv >= CHG_LOW_MV || ma > CHG_LIGHT_MA || ma < 0) chgLowMs = now;
  else if (cap && now - chgLowMs >= CHG_HOLD_MS && (!chgKnown || chgUsedMams < cap / 10 * 9)) {
    chgKnown = true;
    chgUsedMams = cap / 10 * 9;
  }

  int32_t diff = (int32_t)(chgUsedMams / MAMS_PER_UAH) - chgSavedUah;
  if (chgKnown && now - chgSaveMs >= CHG_SAVE_MS && (diff >= 1000 || diff <= -1000)) chargeSaveCount();
}

// ---------------------------------------------------------------------------
// Compass on I2C1, polled from loop()
// ---------------------------------------------------------------------------
// Modules marked HMC5883L are often fitted with a QMC5883L or QMC5883P: other address, registers
// and byte order. The chip is found by address and ID.
//
// The horizontal field vector draws a circle when the tank turns; the steel hull shifts and
// stretches it. H CAL measures its center and radii over a few full clockwise turns, and also how
// the module is mounted: the axis that changes least is the vertical one, the direction in which the
// vector moves shows whether the module is upside down. So it may lie flat, lie face down or stand
// on any edge. What the turns cannot show is where the front of the tank is: that is H SET.
// Before calibration the module is assumed flat, chip up, X arrow forward (Y left): clockwise turns
// move the vector counterclockwise, heading = atan2(y, x).
// No tilt compensation: the heading is right on level ground only, module edges square to the hull.

enum MagChip : uint8_t { MAG_NONE = 0, MAG_HMC5883L = 1, MAG_QMC5883L = 2, MAG_QMC5883P = 3 };

struct MagInfo {
  uint8_t  addr;
  uint8_t  statusReg;    // bit 0 = data ready in all three chips
  uint8_t  dataReg;
  uint16_t lsbPerGauss;  // in the range set by magConfigure()
};
static const MagInfo MAG_INFO[] = {
  {0x00, 0x00, 0x00, 1},
  {0x1E, 0x09, 0x03, 660},     // HMC5883L, +-2.5 G
  {0x0D, 0x06, 0x00, 3000},    // QMC5883L, +-8 G
  {0x2C, 0x09, 0x01, 3750},    // QMC5883P, +-8 G
};

static const uint32_t MAG_MAGIC   = 0x43474D57;    // bytes "WMGC" in FRAM
static const uint8_t  MAG_VERSION = 1;

struct __attribute__((packed)) MagCal {
  uint32_t magic;
  uint8_t  version;
  uint8_t  size;
  uint8_t  chip;         // MagChip the values belong to (raw units differ)
  uint8_t  mount;        // MAG_MIRROR + horizontal axis pair << 1; 0 = flat, chip up
  int16_t  offA, offB;   // center of the circle, raw units
  int16_t  radA, radB;   // radii, raw units
  int16_t  mountDeg;     // added to the measured angle, 0..359 (H SET)
  uint16_t crc;          // CRC-16/CCITT-FALSE over all bytes above
};
static_assert(sizeof(MagCal) + 2 <= 32, "compass record too large for one I2C write");

static const uint8_t MAG_MIRROR = 0x01;
// Horizontal axes for each vertical one, right-handed: vertical Z, X, Y
static const uint8_t MAG_PAIR[3][2] = {{0, 1}, {1, 2}, {2, 0}};

static MagCal   magCal;                // valid only if magCalValid()
static MagChip  magChip = MAG_NONE;
static bool     magValid;              // heading is being measured
static uint32_t magPollMs, magDataMs;
static int16_t  magRaw[3];             // last measurement, X Y Z
static uint32_t magChangeMs;           // when it last differed from the one before
static uint16_t magRestarts;           // chip restarts because of a frozen reading
static float    magFx, magFy;          // filtered field vector, calibrated

static struct {
  bool     active;
  bool     any;                        // first sample taken
  uint32_t startMs;
  int16_t  lo[3], hi[3];               // per axis: X, Y, Z
  int16_t  first[3], last[3];
  int64_t  area2[3];                   // per MAG_PAIR: twice the signed area swept, > 0 = counterclockwise
} magRun;

static bool magCalValid() { return magCal.magic == MAG_MAGIC && magCal.chip == magChip; }

static bool i2cReadRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;      // repeated start
  if (Wire.requestFrom(addr, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = (uint8_t)Wire.read();
  return true;
}

static bool i2cWriteReg(uint8_t addr, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

// QMC chips: bit 7 of a control register resets the chip to standby
static bool magSoftReset(uint8_t addr, uint8_t reg) {
  bool ok = i2cWriteReg(addr, reg, 0x80);
  delay(1);
  return ok && i2cWriteReg(addr, reg, 0x00);
}

// Check the ID, bring the chip to a known state and start continuous measurement. The chip may be
// running already: it keeps its power while the STM32 is reset or flashed.
static bool magConfigure(MagChip chip) {
  const uint8_t a = MAG_INFO[chip].addr;
  uint8_t id[3];
  switch (chip) {
    case MAG_HMC5883L:                                     // 8 averages, 15 Hz, +-2.5 G
      return i2cReadRegs(a, 0x0A, id, 3) && id[0] == 'H' && id[1] == '4' && id[2] == '3' &&
             i2cWriteReg(a, 0x02, 0x02) && i2cWriteReg(a, 0x00, 0x70) && i2cWriteReg(a, 0x01, 0x60) && i2cWriteReg(a, 0x02, 0x00);
    case MAG_QMC5883L:                                     // OSR 512, 50 Hz, +-8 G
      return i2cReadRegs(a, 0x0D, id, 1) && id[0] == 0xFF &&
             magSoftReset(a, 0x0A) && i2cWriteReg(a, 0x0B, 0x01) && i2cWriteReg(a, 0x0A, 0x00) && i2cWriteReg(a, 0x09, 0x15);
    case MAG_QMC5883P:                                     // OSR 8 + 8, 50 Hz, +-8 G, set/reset on
      return i2cReadRegs(a, 0x00, id, 1) && id[0] == 0x80 &&
             magSoftReset(a, 0x0B) && i2cWriteReg(a, 0x29, 0x06) && i2cWriteReg(a, 0x0B, 0x08) && i2cWriteReg(a, 0x0A, 0xC7);
    default:
      return false;
  }
}

static void magBegin() {
  magChip = MAG_NONE;
  magValid = false;
  for (uint8_t c = MAG_HMC5883L; c <= MAG_QMC5883P; c++) {
    if (magConfigure((MagChip)c)) { magChip = (MagChip)c; break; }
  }
  magPollMs = magDataMs = magChangeMs = millis();
}

// X, Y, Z. False = no new data, bus error or out of range.
static bool magRead(int16_t *v) {
  const MagInfo &m = MAG_INFO[magChip];
  uint8_t st, d[6];
  if (!i2cReadRegs(m.addr, m.statusReg, &st, 1) || !(st & 0x01)) return false;
  if (!i2cReadRegs(m.addr, m.dataReg, d, 6)) return false;
  if (magChip == MAG_HMC5883L) {                           // big endian, order X Z Y
    v[0] = (int16_t)((d[0] << 8) | d[1]);
    v[2] = (int16_t)((d[2] << 8) | d[3]);
    v[1] = (int16_t)((d[4] << 8) | d[5]);
    return v[0] != -4096 && v[1] != -4096 && v[2] != -4096;   // -4096 = overflow
  }
  for (uint8_t i = 0; i < 3; i++) v[i] = (int16_t)((d[2 * i + 1] << 8) | d[2 * i]);   // little endian, X Y Z
  return !(st & 0x02);                                     // overflow flag
}

static void magLoadCal() {
  MagCal c;
  if (framPresent && framRead(MAG_REC_ADDR, reinterpret_cast<uint8_t *>(&c), sizeof(c)) &&
      c.magic == MAG_MAGIC && c.version == MAG_VERSION && c.size == sizeof(c) &&
      c.crc == crc16(reinterpret_cast<const uint8_t *>(&c), offsetof(MagCal, crc)) &&
      c.radA > 0 && c.radB > 0 && (c.mount >> 1) < 3 && c.mountDeg >= 0 && c.mountDeg < 360) {
    magCal = c;
  }
}

static bool magSaveCal() {
  if (!framPresent) framPresent = i2cProbe(FRAM_I2C_ADDR);
  if (!framPresent) return false;
  magCal.crc = crc16(reinterpret_cast<const uint8_t *>(&magCal), offsetof(MagCal, crc));
  MagCal check;
  return framWrite(MAG_REC_ADDR, reinterpret_cast<const uint8_t *>(&magCal), sizeof(magCal)) &&
         framRead(MAG_REC_ADDR, reinterpret_cast<uint8_t *>(&check), sizeof(check)) &&
         memcmp(&check, &magCal, sizeof(check)) == 0;
}

// Degrees clockwise from magnetic north, 0..359
static int magHeading() {
  int deg = (int)lroundf(atan2f(magFy, magFx) * 57.29578f);
  if (magCalValid()) deg += magCal.mountDeg;
  return ((deg % 360) + 360) % 360;
}

static void magCalStart() {
  memset(&magRun, 0, sizeof(magRun));
  magRun.active = true;
  magRun.startMs = millis();
}

// Twice the area of the triangle between the origin and two points of the given axis pair
static int64_t magCross(const int16_t *p, const int16_t *q, uint8_t pair) {
  uint8_t a = MAG_PAIR[pair][0], b = MAG_PAIR[pair][1];
  return (int64_t)p[a] * q[b] - (int64_t)q[a] * p[b];
}

static void magCalAdd(const int16_t *v) {
  if (!magRun.any) {
    magRun.any = true;
    memcpy(magRun.lo, v, sizeof(magRun.lo));
    memcpy(magRun.hi, v, sizeof(magRun.hi));
    memcpy(magRun.first, v, sizeof(magRun.first));
  } else {
    for (uint8_t i = 0; i < 3; i++) {
      if (v[i] < magRun.lo[i]) magRun.lo[i] = v[i];
      if (v[i] > magRun.hi[i]) magRun.hi[i] = v[i];
      magRun.area2[i] += magCross(magRun.last, v, i);
    }
  }
  memcpy(magRun.last, v, sizeof(magRun.last));
}

// Accept the run if it looks like at least one full turn in one direction
static bool magCalFinish() {
  magRun.active = false;
  if (!magRun.any || magChip == MAG_NONE) return false;
  int32_t rad[3];
  for (uint8_t i = 0; i < 3; i++) rad[i] = ((int32_t)magRun.hi[i] - magRun.lo[i]) / 2;
  uint8_t pair = 0;                                        // vertical = the axis that changed least
  if (rad[0] < rad[2] && rad[0] <= rad[1]) pair = 1;
  else if (rad[1] < rad[2] && rad[1] < rad[0]) pair = 2;
  uint8_t a = MAG_PAIR[pair][0], b = MAG_PAIR[pair][1];

  int32_t least = MAG_INFO[magChip].lsbPerGauss / 20;      // 0.05 G; the Earth gives ~0.2 G
  if (rad[a] < least || rad[b] < least || rad[a] > 2 * rad[b] || rad[b] > 2 * rad[a]) return false;
  int64_t a2 = magRun.area2[pair] + magCross(magRun.last, magRun.first, pair);   // close the curve
  float turns = (float)a2 / (6.2831853f * (float)rad[a] * (float)rad[b]);
  if (fabsf(turns) < 0.8f) return false;

  uint8_t mount = (uint8_t)(pair << 1) | (turns < 0 ? MAG_MIRROR : 0);
  int16_t deg = magCalValid() && magCal.mount == mount ? magCal.mountDeg : 0;
  memset(&magCal, 0, sizeof(magCal));
  magCal.magic = MAG_MAGIC;
  magCal.version = MAG_VERSION;
  magCal.size = sizeof(magCal);
  magCal.chip = magChip;
  magCal.mount = mount;
  magCal.offA = (int16_t)(((int32_t)magRun.hi[a] + magRun.lo[a]) / 2);
  magCal.offB = (int16_t)(((int32_t)magRun.hi[b] + magRun.lo[b]) / 2);
  magCal.radA = (int16_t)rad[a];
  magCal.radB = (int16_t)rad[b];
  magCal.mountDeg = deg;
  magValid = false;                                        // restart the filter in the new scale
  return true;
}

static void pollCompass() {
  uint32_t now = millis();
  if (magRun.active && now - magRun.startMs >= MAG_CAL_MS) {
    if (!magCalFinish())    Serial.println("EV HCAL FAIL");
    else if (magSaveCal())  Serial.println("EV HCAL OK");
    else                    Serial.println("EV HCAL NOFRAM");   // works until power-off
  }
  if (magChip == MAG_NONE) {
    if (now - magPollMs >= MAG_PROBE_MS) magBegin();
    return;
  }
  if (now - magPollMs < MAG_POLL_MS) return;
  magPollMs = now;

  int16_t v[3];
  if (magRead(v)) {
    magDataMs = now;
    // A working chip is never this quiet. After a dip of its supply an HMC5883L goes back to single
    // measurements: it stops, but still reports "data ready", and the heading freezes.
    if (memcmp(v, magRaw, sizeof(magRaw)) != 0) {
      memcpy(magRaw, v, sizeof(magRaw));
      magChangeMs = now;
    } else if (now - magChangeMs >= MAG_STUCK_MS) {
      magChangeMs = now;
      if (magRestarts < 65535) magRestarts++;
      if (!magConfigure(magChip)) { magChip = MAG_NONE; magValid = false; }
      return;
    }
    if (magRun.active) magCalAdd(v);
    float fx = v[0], fy = v[1];
    if (magCalValid()) {
      const uint8_t *axes = MAG_PAIR[magCal.mount >> 1];
      fx = (float)(v[axes[0]] - magCal.offA) / magCal.radA;
      fy = (float)(v[axes[1]] - magCal.offB) / magCal.radB;
      if (magCal.mount & MAG_MIRROR) fy = -fy;
    }
    if (!magValid) { magFx = fx; magFy = fy; magValid = true; }
    else { magFx += (fx - magFx) * MAG_FILTER; magFy += (fy - magFy) * MAG_FILTER; }
  } else if (now - magDataMs >= MAG_LOST_MS) {
    magChip = MAG_NONE;
    magValid = false;
  }
}

static void setupI2c() {
  Wire.setSCL(I2C_SCL_PIN);
  Wire.setSDA(I2C_SDA_PIN);
  Wire.begin();
  Wire.setClock(400000);               // FRAM: up to 1 MHz, the other modules: 400 kHz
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

  long mah;
  if (parseWord(p, "CAP")) {             // B CAP <mAh> : battery capacity, 0 = not set
    if (!parseLong(p, mah) || !atEnd(p)) { reply("ERR ARGS"); return; }
    if (mah != 0 && (mah < CHG_CAP_MIN || mah > CHG_CAP_MAX)) { reply("ERR RANGE"); return; }
    reply(chargeSetCapacity((uint32_t)mah) ? "OK" : "ERR FRAM");
    return;
  }

  if (parseWord(p, "FULL")) {            // B FULL : the battery is fully charged now
    if (!atEnd(p)) { reply("ERR ARGS"); return; }
    reply(chargeSetFull() ? "OK" : "ERR FRAM");
    return;
  }

  if (parseWord(p, "SOC")) {             // B SOC -> SOC <percent or -1> <used_mAh> <capacity_mAh>
    if (!atEnd(p)) { reply("ERR ARGS"); return; }
    Serial.print("SOC ");
    Serial.print(chargePercent()); Serial.print(' ');
    Serial.print((long)chargeUsedMah()); Serial.print(' ');
    Serial.println((long)chgCapMah);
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

static void handleHeading(char *p) {
  if (atEnd(p)) {                        // H -> HDG <deg> <calibrated> <chip>
    if (!magValid) { reply("ERR NODATA"); return; }
    Serial.print("HDG ");
    Serial.print(magHeading()); Serial.print(' ');
    Serial.print(magCalValid() ? 1 : 0); Serial.print(' ');
    Serial.println((int)magChip);
    return;
  }

  if (parseWord(p, "RAW")) {             // H RAW -> RAW <x> <y> <z> <chip> <restarts>
    if (!atEnd(p)) { reply("ERR ARGS"); return; }
    if (!magValid) { reply("ERR NODATA"); return; }
    Serial.print("RAW ");
    for (uint8_t i = 0; i < 3; i++) { Serial.print((int)magRaw[i]); Serial.print(' '); }
    Serial.print((int)magChip); Serial.print(' ');
    Serial.println((int)magRestarts);
    return;
  }

  long deg;
  if (parseWord(p, "CAL")) {             // H CAL : collect for MAG_CAL_MS, then EV HCAL ...
    if (!atEnd(p)) { reply("ERR ARGS"); return; }
    if (!magValid) { reply("ERR NODATA"); return; }
    magCalStart();
    reply("OK");
    return;
  }

  if (parseWord(p, "SET")) {             // H SET <deg> : the tank points there now
    if (!parseLong(p, deg) || !atEnd(p)) { reply("ERR ARGS"); return; }
    if (deg < 0 || deg > 359) { reply("ERR RANGE"); return; }
    if (!magValid) { reply("ERR NODATA"); return; }
    if (!magCalValid()) { reply("ERR NOCAL"); return; }
    magCal.mountDeg = (int16_t)((magCal.mountDeg + deg - magHeading() + 720) % 360);
    reply(magSaveCal() ? "OK" : "ERR FRAM");
    return;
  }

  if (parseWord(p, "RST")) {             // H RST : forget the calibration
    if (!atEnd(p)) { reply("ERR ARGS"); return; }
    memset(&magCal, 0, sizeof(magCal));
    magRun.active = false;
    magValid = false;
    reply(magSaveCal() ? "OK" : "ERR FRAM");
    return;
  }

  reply("ERR ARGS");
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

// G -> ALL <tgtL> <tgtR> <curL> <curR> <failsafe> <mV> <mA> <over> <soc> <deg> <cal> <uptime>
// Uptime in seconds since power-up (wraps after 49 days). A value that is not available is sent as "-"
static void sendAll() {
  int16_t tl, tr; int32_t cl, cr; bool fs;
  {
    IrqLock lock;
    tl = motL.target; tr = motR.target;
    cl = motL.cur_q8 / 256; cr = motR.cur_q8 / 256;
    fs = failsafe;
  }
  char s[112];
  int n = snprintf(s, sizeof(s), "ALL %d %d %d %d %d", tl, tr, (int)cl, (int)cr, fs ? 1 : 0);
  if (batValid) n += snprintf(s + n, sizeof(s) - n, " %u %ld %d", (unsigned)batteryMv(), (long)batteryMa(), curOver ? 1 : 0);
  else          n += snprintf(s + n, sizeof(s) - n, " - - -");
  int soc = chargePercent();
  if (soc >= 0) n += snprintf(s + n, sizeof(s) - n, " %d", soc);
  else          n += snprintf(s + n, sizeof(s) - n, " -");
  if (magValid) n += snprintf(s + n, sizeof(s) - n, " %d %d", magHeading(), magCalValid() ? 1 : 0);
  else          n += snprintf(s + n, sizeof(s) - n, " - -");
  snprintf(s + n, sizeof(s) - n, " %lu", (unsigned long)(millis() / 1000));
  Serial.println(s);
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

    case 'G':  // everything that changes while running, in one line
      if (!atEnd(p)) { reply("ERR ARGS"); return; }
      touchHost();
      sendAll();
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

    case 'B':  // battery: B | B CAL <mV> | B RST | B SCL | B CAP <mAh> | B FULL | B SOC
      touchHost();
      handleBattery(p);
      return;

    case 'I':  // battery current
      if (!atEnd(p)) { reply("ERR ARGS"); return; }
      touchHost();
      sendCurrent();
      return;

    case 'H':  // compass: H | H CAL | H SET <deg> | H RST
      touchHost();
      handleHeading(p);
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

static void drawCentered(int cx, int y, const char *str) {
  oled.drawStr(cx - oled.getStrWidth(str) / 2, y, str);
}

// Vertical track bar: up = forward. side: +1 = marker on the right of the bar, -1 = on the left
static void drawTrack(int x, int side, const char *label, int cur, int tgt) {
  const int w = 13, top = 23, h = 81, cy = top + h / 2, half = h / 2 - 2;
  char s[12];
  oled.setFont(u8g2_font_6x10_tf);
  drawCentered(x + w / 2 + 1, 21, label);
  oled.drawFrame(x, top, w, h);
  int len = cur * half / SPEED_MAX;
  if (len > 0)      oled.drawBox(x + 2, cy - len, w - 4, len);
  else if (len < 0) oled.drawBox(x + 2, cy + 1, w - 4, -len);
  oled.drawHLine(x - (side < 0 ? 2 : 0), cy, w + 2);
  int ty = cy - tgt * half / SPEED_MAX;
  int mx = side > 0 ? x + w + 1 : x - 2;
  // target marker, points at the bar
  oled.drawTriangle(mx, ty, mx + side * 5, ty - 4, mx + side * 5, ty + 4);
  oled.setFont(u8g2_font_5x7_tf);
  snprintf(s, sizeof(s), "%+d", cur);
  oled.drawStr(side > 0 ? 0 : 128 - oled.getStrWidth(s), 114, s);
}

// North-up dial: the arrow shows where the front of the tank points
static void drawCompass(int cx, int cy, int rad) {
  char s[16];
  oled.setFont(u8g2_font_6x10_tf);
  oled.drawStr(cx - 2, cy - rad - 2, "N");
  oled.drawCircle(cx, cy, rad);
  oled.drawVLine(cx, cy - rad, 4);
  oled.drawVLine(cx, cy + rad - 3, 4);
  oled.drawHLine(cx - rad, cy, 4);
  oled.drawHLine(cx + rad - 3, cy, 4);

  if (magRun.active) {                                       // seconds left to keep turning
    uint32_t gone = millis() - magRun.startMs;
    snprintf(s, sizeof(s), "%lu", gone < MAG_CAL_MS ? (unsigned long)(MAG_CAL_MS - gone + 999) / 1000 : 0UL);
    oled.drawStr(cx - oled.getStrWidth(s) / 2, cy + 4, s);
    snprintf(s, sizeof(s), "TURN R");
  } else if (magValid) {
    int deg = magHeading();
    float a = deg * 0.01745329f, sn = sinf(a), cs = cosf(a);
    // Arrow outline for heading 0, pixels: right of / toward the front from the center
    const int tip = rad - 5, wing = rad * 2 / 5, tail = rad / 2, notch = rad / 4;
    auto px = [&](int r, int f) { return cx + (int)lroundf(r * cs + f * sn); };
    auto py = [&](int r, int f) { return cy + (int)lroundf(r * sn - f * cs); };
    int tx = px(0, tip), ty = py(0, tip), nx = px(0, -notch), ny = py(0, -notch);
    oled.drawTriangle(tx, ty, px(-wing, -tail), py(-wing, -tail), nx, ny);
    oled.drawTriangle(tx, ty, px(wing, -tail), py(wing, -tail), nx, ny);
    static const char *const names[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
    if (magCalValid()) snprintf(s, sizeof(s), "%d\xB0 %s", deg, names[((deg * 2 + 45) / 90) % 8]);
    else               snprintf(s, sizeof(s), "%d\xB0 ?", deg);   // ? = not calibrated
  } else {
    oled.drawStr(cx - 5, cy + 4, "--");
    snprintf(s, sizeof(s), "NO MAG");
  }
  oled.drawStr(cx - oled.getStrWidth(s) / 2, cy + rad + 9, s);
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

  drawTrack(0, 1, "L", (int)cl, tl);
  drawTrack(115, -1, "R", (int)cr, tr);
  drawCompass(64, 56, 34);
  oled.setFont(u8g2_font_6x10_tf);

  // State of charge: battery icon and percent
  int soc = chargePercent();
  oled.drawFrame(33, 103, 33, 12);
  oled.drawBox(66, 106, 2, 6);
  int fill = soc > 0 ? 29 * soc / 100 : 0;
  if (fill) oled.drawBox(35, 105, fill, 8);
  if (soc >= 0) snprintf(s, sizeof(s), "%d%%", soc);
  else          snprintf(s, sizeof(s), "--%%");
  oled.drawStr(71, 113, s);

  // Bottom row: voltage on the left, power on the right, current centered in the gap between them
  if (batValid) {
    unsigned cv = (batteryMv() + 5) / 10;                      // centivolts, rounded
    int32_t ma = batteryMa();
    unsigned long mag = ma < 0 ? -ma : ma;
    unsigned long ca = (mag + 5) / 10;                         // centiamps, rounded
    unsigned long w = (mag * batteryMv() / 1000 + 500) / 1000;
    if (batteryPresent()) snprintf(s, sizeof(s), "%u.%02uV", cv / 100, cv % 100);
    else                  snprintf(s, sizeof(s), "NO BAT");
    oled.drawStr(0, 127, s);
    int left = oled.getStrWidth(s);
    snprintf(s, sizeof(s), "%luW", w);
    drawRight(127, s);
    int right = 128 - oled.getStrWidth(s);
    snprintf(s, sizeof(s), "%s%lu.%02luA%s", ma < 0 ? "-" : "", ca / 100, ca % 100,
             curOver ? "!" : "");                              // ! = above the measuring range
    drawCentered((left + right) / 2, 127, s);
  } else {
    oled.drawStr(0, 127, "--.--V");
    drawCentered(64, 127, "--.--A");
    drawRight(127, "--W");
  }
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
  chargeLoad();
  magLoadCal();
  magBegin();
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
  if (magChip == MAG_NONE) reply("EV NOMAG");
}

void loop() {
  pollSerial();
  pollBattery();
  pollCharge();
  pollCompass();
  pollOled();
  pollLed();

  // Report failsafe transitions (the ISR only sets the flag)
  static bool fsReported = false;
  bool fs = failsafe;
  if (fs && !fsReported) reply("EV FAILSAFE");
  fsReported = fs;
}
