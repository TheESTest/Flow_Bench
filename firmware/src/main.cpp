/*
 * Flow Bench — firmware for the flow bench PCB (FB-PCB rev 1, ESP32-S3-WROOM-1-N16R8)
 *
 * Reads every sensor on a fixed clock and streams one JSON line per sample to the Raspberry Pi.
 * No flow maths here: the ESP32 reports raw engineering units (Pa, V, degC, A) and the Pi does
 * everything else, which keeps this file small and stable while the Python side iterates.
 *
 * Links:    USB: UART0 -> CP2102N -> the board's USB-C port, 921600 baud (/dev/ttyUSB0 on the Pi).
 *           The CP2102N's DTR/RTS drive EN/IO0 through the usual two-transistor circuit, so
 *           esptool flashes it without touching the BOOT or RESET buttons.
 *           I2C backup: this ESP32 is an I2C slave at 0x42 on TP13 (GPIO1, SDA) and TP14 (GPIO2,
 *           SCL), wired to the Pi's pins 3 and 5 (/dev/i2c-1). It carries the same lines, so the
 *           bench keeps working if the USB cable or connector fails. Framing: pilink.h.
 *           Every line goes to both links; samples go to I2C at its own, lower rate. Lines other
 *           than samples carry "eid", a running number, so the Pi can drop the second copy.
 * Pins:     the PIN_ constants below, taken from the KiCad netlist. README "Firmware" lists them.
 *
 * Output (one line per sample, 50 Hz default):
 *   {"seq":1,"ms":1234,"hsc0":6967.2,"sdp":152.317,"maf_v":2.4312,"v5":4.996,"iat_v":1.6021,
 *    "v33":3.301,"baro":101325.0,"t_amb":22.41,"rh":44.8,"t_brd":27.03,"t_str":22.75,
 *    "ct1":8.12,"ct2":0.00,"ct3":0.00,"ct4":0.00,"v12":12.06,"rly":1,"lim":3,"enc":0,"encz":0,
 *    "pos1":0,"pos2":0,"mov":0,"st0":0,"flags":0}
 *
 *   hsc0          Honeywell HSC (test pressure), Pa, sign = Port 1 - Port 2
 *   sdp           Sensirion SDP810 (pitot), Pa
 *   maf_v, v5     MAF signal and the MAF's 5 V reference, volts at the source (dividers undone)
 *   iat_v, v33    MAF air-temperature thermistor (10k pull-up to 3.3 V) and the 3.3 V rail, volts
 *   baro, t_amb, rh   ambient air: the remote BME280 on the I2C port if one is plugged in,
 *                 otherwise the BME280 on the board
 *   t_brd         the board's own BME280 temperature: how warm the enclosure is
 *   t_str         DS18B20 probe in the airstream, degC
 *   ct1..ct4      motor currents from the SCT-013-030 clamps, A RMS over the last second
 *   v12           the 12 V supply, volts
 *   rly           relay outputs, bit 0 = relay 1
 *   lim           limit-switch inputs as read, bit 0 = LIMIT1 (1 = input high, i.e. switch open)
 *   enc, encz     swirl-meter encoder: quadrature count (x4) and index pulses
 *   pos1, pos2    stepper positions, steps; mov = which steppers are moving (bit 0 = stepper 1)
 *   st0           Honeywell status bits (0 normal, 2 stale, 1/3 fault)
 *   flags         bitfield of missing or faulty sensors, see F_* below
 *   any number    null when that sensor is absent or failed this cycle
 *
 * Commands (newline-terminated, any case) on either link; replies go to both:
 *   PING                     -> {"type":"pong",...}
 *   INFO                     -> {"type":"info",...}  inventory
 *   SCAN                     -> {"type":"scan","bus":"main","addr":[37,40,...]}, then "scan_done"
 *   RATE <hz>                -> sample rate of the link the command came in on: USB 1..100
 *                               (default 50), I2C 1..20 and never above USB's (default 10)
 *   RELAY <1-4> ON|OFF       -> {"type":"relay","ch":n,"on":true}. A relay drops out by itself 10 s
 *                               after the last RELAY command ("reason":"timeout"), and at once if the
 *                               12 V supply goes ("reason":"12v_lost"); ON is refused without 12 V.
 *   ENC ZERO                 -> clear the encoder counts
 *   ENA <1-2> <0|1>          -> stepper ENABLE output level (raw: see the stepper notes below)
 *   MOVE <1-2> <steps> <hz>  -> relative move, signed steps, 1..10000 steps/s
 *   HOME <1-2> <+1|-1> <hz> [max steps] -> move toward the limit switch, zero the position there
 *   STOP [1-2]               -> stop one stepper, or both
 *   LIMPOL <1-2> LOW|HIGH    -> which input level means "limit reached" (default LOW: switch to GND)
 *   DIAG                     -> clamp ADC interrupt/read counters and I2C link counters, for bring-up
 *   REBOOT                   -> restart the ESP32
 *   Moves end with {"type":"move","axis":n,"pos":p,"reason":"done|limit|stop|travel"}.
 */

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdarg.h>

#include <Adafruit_BME280.h>
#include <Adafruit_BMP280.h>
#include <driver/gpio.h>
#include <driver/pulse_cnt.h>
#include <esp_log.h>
#include <esp_rom_sys.h>
#include <esp_system.h>
#include <hal/gpio_ll.h>
#include <soc/gpio_struct.h>

#include "pilink.h"

#define FW_VERSION "2.1.0"
#define BOARD_NAME "FB-PCB-1"

// ============================================================================ pins (KiCad netlist)
static constexpr int PIN_ADS_CT_A_RDY = 4;            // U34 ALERT/RDY: CT1, CT2 (10k pull-up)
static constexpr int PIN_ADS_CT_B_RDY = 5;            // U35 ALERT/RDY: CT3, CT4, 12 V sense
static constexpr int PIN_ONEWIRE = 8;                 // J43, 4.7k pull-up to 3.3 V
static constexpr int PIN_STATUS_LED = 9;              // D38, green, high = on
static constexpr int PIN_I2C_SDA = 10;                // 2.2k pull-ups on the board
static constexpr int PIN_I2C_SCL = 11;
static constexpr int PIN_RELAY[] = {12, 13, 14, 15};  // J45 pins 2-5; 10k pull-downs hold them off in reset
static constexpr int PIN_STEP[2] = {16, 21};          // through U25 (74LVC8T245) to J34/J35 and J36/J37
static constexpr int PIN_DIR[2] = {17, 38};
static constexpr int PIN_EN[2] = {18, 47};
static constexpr int PIN_LIMIT[2] = {39, 40};         // J46/J47: 4.7k pull-up, 10k + C filter
static constexpr int PIN_ENC_A = 41;                  // J44 through the U27 Schmitt buffer
static constexpr int PIN_ENC_B = 42;
static constexpr int PIN_ENC_Z = 48;
static constexpr int PIN_PI_SDA = 1;                  // TP13 -> Pi pin 3 (GPIO2, SDA1)
static constexpr int PIN_PI_SCL = 2;                  // TP14 -> Pi pin 5 (GPIO3, SCL1); the Pi has the pull-ups

static auto& Link = Serial;                           // UART0 (USB CDC is off: see platformio.ini)
static constexpr uint32_t LINK_BAUD = 921600;         // 50 Hz x ~450 B; the CP2102N runs to 3 Mbaud
static constexpr uint8_t PI_I2C_ADDR = 0x42;          // the I2C backup link: this ESP32's slave address

enum LinkId : uint8_t { LINK_USB = 1, LINK_PI = 2 };  // bit flags: where a line goes, where a command came from

// ============================================================================ I2C
static constexpr uint32_t I2C_HZ = 400000;            // the Honeywell's maximum
static constexpr uint8_t ADDR_SDP = 0x25;             // SDP810-500Pa
static constexpr uint8_t ADDR_HSC = 0x28;             // HSCDRRN400MD2A3: output code "2" = 0x28
static constexpr uint8_t ADDR_ADS_MAF = 0x48;         // U23, ADDR to GND
static constexpr uint8_t ADDR_ADS_CT_A = 0x49;        // U34, ADDR to VDD
static constexpr uint8_t ADDR_ADS_CT_B = 0x4B;        // U35, ADDR to SCL
static constexpr uint8_t ADDR_ENV_BOARD = 0x76;       // U26 BME280, SDO to GND
static constexpr uint8_t ADDR_ENV_REMOTE = 0x77;      // a remote BME280 on J42 (Adafruit's default)

// HSCDRRN400MD2A3: +/-400 mbar differential, transfer function A (10 %..90 % of 2^14 counts).
static constexpr float HSC_PMIN_PA = -40000.0f;
static constexpr float HSC_PMAX_PA = 40000.0f;
static constexpr float HSC_OUT_MIN = 1638.0f;
static constexpr float HSC_OUT_MAX = 14746.0f;

// SDP8xx datasheet section 6.3
static constexpr uint16_t SDP_CMD_START_DP_AVG = 0x3615;   // diff. pressure comp., average till read
static constexpr uint16_t SDP_CMD_STOP = 0x3FF9;

// Analog scaling (resistor values from the schematic)
static constexpr float MAF_DIVIDER = 2.0f;                  // R89/R90, 10k/10k
static constexpr float V5_DIVIDER = 2.0f;                   // R91/R92, 10k/10k
static constexpr float V12_DIVIDER = (100.0f + 22.0f) / 22.0f;   // R132/R133
static constexpr float CT_AMPS_PER_VOLT = 30.0f;           // SCT-013-030: 30 A gives 1 V RMS
static constexpr float V12_LOST_V = 9.0f;                   // below this the 12 V supply is "gone"
static constexpr float V12_OK_V = 10.5f;                    // and back above this, it's "present"

// ============================================================================ timing
static uint32_t samplePeriodMs = 20;              // 50 Hz; RATE on USB changes it
static uint32_t piPeriodMs = 100;                 // samples over I2C: 10 Hz; RATE on I2C changes it
static constexpr uint32_t ENV_PERIOD_MS = 1000;
static constexpr uint32_t DS18B20_CONV_MS = 800;  // 12-bit conversion takes 750 ms
static constexpr uint32_t RETRY_PERIOD_MS = 3000; // re-probe missing sensors
static constexpr uint32_t CT_WINDOW_MS = 1000;    // RMS window for the clamps

// ============================================================================ health flags
enum : uint16_t {
    F_HSC = 1u << 0,     // Honeywell (test pressure)
    // 1u << 1 was the second Honeywell (venturi) on the prototype; not on this board
    F_SDP = 1u << 2,
    F_ADS = 1u << 3,     // the MAF's ADS1115 (U23)
    F_ENV = 1u << 4,     // no BME280/BMP280 at all
    F_NO_RH = 1u << 5,   // the ambient sensor is a BMP280: no humidity
    F_DS18 = 1u << 6,
    F_CT = 1u << 7,      // a clamp ADS1115 (U34 or U35) isn't answering
    F_V12 = 1u << 8,     // the 12 V supply is off or low: no MAF, no relays
};

// ============================================================================ JSON line builder
class JsonLine {
public:
    JsonLine() { put("{"); }

    JsonLine& num(const char* key, float v, int decimals) {
        field(key);
        if (isfinite(v)) put("%.*f", decimals, (double)v);
        else put("null");
        return *this;
    }
    JsonLine& u32(const char* key, uint32_t v) { field(key); put("%lu", (unsigned long)v); return *this; }
    JsonLine& i32(const char* key, int32_t v) { field(key); put("%ld", (long)v); return *this; }
    JsonLine& str(const char* key, const char* v) { field(key); put("\"%s\"", v); return *this; }
    JsonLine& flag(const char* key, bool v) { field(key); put(v ? "true" : "false"); return *this; }
    JsonLine& raw(const char* key, const char* json) { field(key); put("%s", json); return *this; }

    // Close the line and send it to the links in `to` (LinkId bits). Call once, with linkLock held.
    void send(uint8_t to) {
        put("}\n");
        if (overflow_) return;
        if (to & LINK_USB) Link.write(reinterpret_cast<const uint8_t*>(buf_), len_);
        if (to & LINK_PI) pilink::write(buf_, len_);
    }

private:
    char buf_[768];
    size_t len_ = 0;
    bool first_ = true;
    bool overflow_ = false;

    void field(const char* key) {
        if (!first_) put(",");
        first_ = false;
        put("\"%s\":", key);
    }
    void put(const char* fmt, ...) {
        if (overflow_) return;
        va_list ap;
        va_start(ap, fmt);
        int n = vsnprintf(buf_ + len_, sizeof(buf_) - len_, fmt, ap);
        va_end(ap);
        if (n < 0 || (size_t)n >= sizeof(buf_) - len_) { overflow_ = true; return; }
        len_ += n;
    }
};

// Several tasks write lines; one at a time, or they interleave mid-line.
static SemaphoreHandle_t linkLock;
static uint32_t eventId = 0;

// Every line but a sample: to both links, numbered so the Pi keeps only the first copy to arrive.
static void sendLocked(JsonLine& j) {
    xSemaphoreTake(linkLock, portMAX_DELAY);
    j.u32("eid", ++eventId);
    j.send(LINK_USB | LINK_PI);
    xSemaphoreGive(linkLock);
}

// A sample: its "seq" already makes it unique. `to` says which links are due one.
static void sendSample(JsonLine& j, uint8_t to) {
    xSemaphoreTake(linkLock, portMAX_DELAY);
    j.send(to);
    xSemaphoreGive(linkLock);
}

// ============================================================================ I2C helpers

// Free a bus left hung by a reset mid-transaction: clock SCL until the slave releases SDA,
// then issue a STOP. Cheap insurance for a bench that gets power-cycled a lot.
static void i2cBusRecover() {
    pinMode(PIN_I2C_SDA, INPUT_PULLUP);
    pinMode(PIN_I2C_SCL, OUTPUT_OPEN_DRAIN);
    digitalWrite(PIN_I2C_SCL, HIGH);
    delayMicroseconds(5);
    for (int i = 0; i < 9 && digitalRead(PIN_I2C_SDA) == LOW; ++i) {
        digitalWrite(PIN_I2C_SCL, LOW);  delayMicroseconds(5);
        digitalWrite(PIN_I2C_SCL, HIGH); delayMicroseconds(5);
    }
    pinMode(PIN_I2C_SDA, OUTPUT_OPEN_DRAIN);
    digitalWrite(PIN_I2C_SDA, LOW);  delayMicroseconds(5);
    digitalWrite(PIN_I2C_SCL, HIGH); delayMicroseconds(5);
    digitalWrite(PIN_I2C_SDA, HIGH); delayMicroseconds(5);
    pinMode(PIN_I2C_SDA, INPUT);
    pinMode(PIN_I2C_SCL, INPUT);
}

static bool i2cProbe(uint8_t addr) {
    Wire.beginTransmission(addr);
    return Wire.endTransmission() == 0;
}

static bool i2cCmd16(uint8_t addr, uint16_t cmd) {
    Wire.beginTransmission(addr);
    Wire.write(uint8_t(cmd >> 8));
    Wire.write(uint8_t(cmd & 0xFF));
    return Wire.endTransmission() == 0;
}

static uint8_t readChipId(uint8_t addr) {   // BME280/BMP280 ID register 0xD0
    Wire.beginTransmission(addr);
    Wire.write(0xD0);
    if (Wire.endTransmission(false) != 0) return 0;
    if (Wire.requestFrom(addr, (uint8_t)1) != 1) return 0;
    return Wire.read();
}

// ============================================================================ ADS1115 registers
// A small register-level driver: the clamps need continuous conversions paced by ALERT/RDY,
// which the usual library doesn't do, and the MAF reads need a timeout rather than a spin.
namespace ads {
constexpr uint8_t REG_CONV = 0x00, REG_CFG = 0x01, REG_LO = 0x02, REG_HI = 0x03;
constexpr uint16_t OS_START = 0x8000;            // write: start a single conversion; read: 1 = idle
constexpr uint16_t MUX_0_3 = 0x1000, MUX_1_3 = 0x2000;
constexpr uint16_t MUX_0_G = 0x4000, MUX_1_G = 0x5000, MUX_2_G = 0x6000, MUX_3_G = 0x7000;
constexpr uint16_t PGA_4V096 = 0x0200, PGA_2V048 = 0x0400;
constexpr uint16_t MODE_CONT = 0x0000, MODE_SINGLE = 0x0100;
constexpr uint16_t DR_860 = 0x00E0;
constexpr uint16_t COMP_QUE_1 = 0x0000;          // ALERT/RDY enabled (conversion-ready with the thresholds below)
constexpr uint16_t COMP_OFF = 0x0003;

static bool write(uint8_t addr, uint8_t reg, uint16_t v) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(uint8_t(v >> 8));
    Wire.write(uint8_t(v & 0xFF));
    return Wire.endTransmission() == 0;
}

static bool pointTo(uint8_t addr, uint8_t reg) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    return Wire.endTransmission() == 0;
}

static bool readHere(uint8_t addr, uint16_t& v) {   // two bytes from wherever the pointer is
    if (Wire.requestFrom(addr, (uint8_t)2) != 2) return false;
    const uint8_t hi = Wire.read(), lo = Wire.read();
    v = (uint16_t(hi) << 8) | lo;
    return true;
}

static bool read(uint8_t addr, uint8_t reg, uint16_t& v) {
    return pointTo(addr, reg) && readHere(addr, v);
}

static float lsbVolts(uint16_t pga) { return (pga == PGA_2V048 ? 2.048f : 4.096f) / 32768.0f; }

// One single-shot conversion, waiting for it to finish (~1.2 ms at 860 SPS).
static bool single(uint8_t addr, uint16_t mux, uint16_t pga, float& volts) {
    if (!write(addr, REG_CFG, OS_START | mux | pga | MODE_SINGLE | DR_860 | COMP_OFF)) return false;
    delayMicroseconds(1100);
    const uint32_t t0 = micros();
    uint16_t cfg = 0;
    for (;;) {
        if (!read(addr, REG_CFG, cfg)) return false;
        if (cfg & OS_START) break;                        // conversion done
        if (micros() - t0 > 5000) return false;
        delayMicroseconds(60);
    }
    uint16_t raw;
    if (!read(addr, REG_CONV, raw)) return false;
    volts = float(int16_t(raw)) * lsbVolts(pga);
    return true;
}
}  // namespace ads

// ============================================================================ Honeywell HSC
struct HscReading {
    bool ok;
    uint8_t status;   // 0 normal, 1 command mode, 2 stale, 3 diagnostic fault
    float pa;
};

static HscReading readHsc() {
    HscReading r{false, 3, NAN};
    if (Wire.requestFrom(ADDR_HSC, (uint8_t)4) != 4) return r;
    const uint8_t b0 = Wire.read(), b1 = Wire.read();
    Wire.read(); Wire.read();   // bytes 3-4: die temperature, not used
    r.status = b0 >> 6;
    const uint16_t counts = (uint16_t(b0 & 0x3F) << 8) | b1;
    r.pa = (float(counts) - HSC_OUT_MIN) * (HSC_PMAX_PA - HSC_PMIN_PA) /
               (HSC_OUT_MAX - HSC_OUT_MIN) + HSC_PMIN_PA;
    // "stale" only means we read faster than the ~2 kHz update; the value is still valid.
    r.ok = (r.status == 0 || r.status == 2);
    return r;
}

// ============================================================================ Sensirion SDP810
// CRC-8, polynomial 0x31, init 0xFF (SDP8xx datasheet section 6.4)
static uint8_t crc8(const uint8_t* data, size_t n) {
    uint8_t crc = 0xFF;
    for (size_t i = 0; i < n; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b)
            crc = (crc & 0x80) ? uint8_t((crc << 1) ^ 0x31) : uint8_t(crc << 1);
    }
    return crc;
}

static bool sdpBegin() {
    // Stop first: if the ESP32 rebooted while the SDP kept power, it is still in continuous
    // mode and will ignore a second start command (datasheet section 6.3.1).
    i2cCmd16(ADDR_SDP, SDP_CMD_STOP);
    delay(2);
    if (!i2cCmd16(ADDR_SDP, SDP_CMD_START_DP_AVG)) return false;
    delay(20);   // first result after 8 ms, full accuracy after a further 12 ms
    return true;
}

static bool readSdp(float& pa) {
    uint8_t d[9];
    if (Wire.requestFrom(ADDR_SDP, (uint8_t)9) != 9) return false;
    for (uint8_t& x : d) x = Wire.read();
    for (int i = 0; i < 9; i += 3)
        if (crc8(&d[i], 2) != d[i + 2]) return false;
    const int16_t raw = int16_t((d[0] << 8) | d[1]);
    const uint16_t scale = uint16_t((d[6] << 8) | d[7]);   // 60 /Pa for the 500 Pa part
    if (scale == 0) return false;
    pa = float(raw) / float(scale);
    return true;
}

// ============================================================================ BME280 / BMP280
// Two possible sensors: the one on the board (0x76, inside the enclosure, so it reads warm) and
// a remote one on the I2C port J42 (0x77) for the real room air. Ambient = remote if present.
enum class EnvKind { None, BME280, BMP280 };

struct EnvSensor {
    uint8_t addr;
    EnvKind kind = EnvKind::None;
    Adafruit_BME280 bme;
    Adafruit_BMP280 bmp{&Wire};
    float baroPa = NAN, tempC = NAN, rh = NAN;

    explicit EnvSensor(uint8_t a) : addr(a) {}

    void begin() {
        kind = EnvKind::None;
        const uint8_t id = readChipId(addr);
        if (id == 0x60 && bme.begin(addr, &Wire)) {
            // Normal mode at 2 Hz with light oversampling: register reads never block the
            // sample loop, and the sensor barely warms itself.
            bme.setSampling(Adafruit_BME280::MODE_NORMAL, Adafruit_BME280::SAMPLING_X2,
                            Adafruit_BME280::SAMPLING_X16, Adafruit_BME280::SAMPLING_X2,
                            Adafruit_BME280::FILTER_X2, Adafruit_BME280::STANDBY_MS_500);
            kind = EnvKind::BME280;
        } else if ((id == 0x56 || id == 0x57 || id == 0x58) && bmp.begin(addr, id)) {
            kind = EnvKind::BMP280;
        }
    }

    void read() {
        switch (kind) {
        case EnvKind::BME280:
            tempC = bme.readTemperature();
            baroPa = bme.readPressure();
            rh = bme.readHumidity();
            break;
        case EnvKind::BMP280:
            tempC = bmp.readTemperature();
            baroPa = bmp.readPressure();
            rh = NAN;
            break;
        case EnvKind::None:
            tempC = baroPa = rh = NAN;
            break;
        }
        // A sensor unplugged mid-run reads back nonsense rather than failing. Forget it, so the
        // ambient falls back to the board's sensor; the 3 s re-probe finds it again.
        if (!(baroPa > 30000.0f && baroPa < 120000.0f)) {
            baroPa = tempC = rh = NAN;
            kind = EnvKind::None;
        }
    }

    const char* name() const {
        return kind == EnvKind::BME280 ? "BME280" : kind == EnvKind::BMP280 ? "BMP280" : "none";
    }
};

static EnvSensor envBoard(ADDR_ENV_BOARD);
static EnvSensor envRemote(ADDR_ENV_REMOTE);

static const EnvSensor& ambient() {
    return envRemote.kind != EnvKind::None ? envRemote : envBoard;
}

// ============================================================================ DS18B20 (1-Wire)
// A small bit-banged driver on the ESP-IDF GPIO API. Timings follow Maxim AN126 (standard
// speed), with the read sample moved earlier for margin. One sensor on the bus, so it
// addresses it with SKIP ROM rather than searching.
class Ds18b20 {
public:
    explicit Ds18b20(int pin) : pin_(gpio_num_t(pin)) {}

    void begin() {
        gpio_reset_pin(pin_);
        gpio_set_direction(pin_, GPIO_MODE_INPUT_OUTPUT_OD);   // drive low, or let go
        // The board's 4.7k does the real pulling up; the weak internal one only stops an empty
        // pin floating low, which would look like a probe answering the reset.
        gpio_set_pull_mode(pin_, GPIO_PULLUP_ONLY);
        gpio_set_level(pin_, 1);
    }

    bool startConversion() {   // 12-bit conversion (750 ms). False if nothing answered.
        if (!reset()) return false;
        writeByte(0xCC);   // SKIP ROM
        writeByte(0x44);   // CONVERT T
        return true;
    }

    bool readTempC(float& t) {
        if (!reset()) return false;
        writeByte(0xCC);   // SKIP ROM
        writeByte(0xBE);   // READ SCRATCHPAD
        uint8_t d[9];
        bool allZero = true;
        for (uint8_t& b : d) { b = readByte(); allZero = allZero && b == 0; }
        // All zeros passes the CRC, and is what a line held low reads back.
        if (allZero || crc8Maxim(d, 8) != d[8]) return false;
        t = float(int16_t((d[1] << 8) | d[0])) / 16.0f;
        return true;
    }

private:
    gpio_num_t pin_;
    portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;

    bool reset() {
        // An idle bus sits high. Stuck low means a short or no pull-up; a presence read is then
        // meaningless. Allow 250 us for a long cable to rise.
        for (int us = 0; gpio_get_level(pin_) == 0; us += 5) {
            if (us >= 250) return false;
            esp_rom_delay_us(5);
        }
        gpio_set_level(pin_, 0);
        esp_rom_delay_us(480);
        portENTER_CRITICAL(&lock_);
        gpio_set_level(pin_, 1);
        esp_rom_delay_us(70);
        const bool present = gpio_get_level(pin_) == 0;   // device pulls low to say "here"
        portEXIT_CRITICAL(&lock_);
        esp_rom_delay_us(410);
        return present;
    }
    void writeBit(bool one) {
        portENTER_CRITICAL(&lock_);
        gpio_set_level(pin_, 0);
        esp_rom_delay_us(one ? 6 : 60);
        gpio_set_level(pin_, 1);
        portEXIT_CRITICAL(&lock_);
        esp_rom_delay_us(one ? 64 : 10);
    }
    bool readBit() {
        portENTER_CRITICAL(&lock_);
        gpio_set_level(pin_, 0);
        esp_rom_delay_us(3);
        gpio_set_level(pin_, 1);
        esp_rom_delay_us(8);                               // sample well inside the 15 us window
        const bool bit = gpio_get_level(pin_) != 0;
        portEXIT_CRITICAL(&lock_);
        esp_rom_delay_us(55);
        return bit;
    }
    void writeByte(uint8_t v) {
        for (int i = 0; i < 8; ++i) writeBit(v & (1u << i));   // LSB first
    }
    uint8_t readByte() {
        uint8_t v = 0;
        for (int i = 0; i < 8; ++i) if (readBit()) v |= uint8_t(1u << i);
        return v;
    }
    static uint8_t crc8Maxim(const uint8_t* d, size_t n) {   // x^8+x^5+x^4+1, reflected
        uint8_t crc = 0;
        for (size_t i = 0; i < n; ++i) {
            uint8_t b = d[i];
            for (int j = 0; j < 8; ++j) {
                const uint8_t mix = (crc ^ b) & 1;
                crc >>= 1;
                if (mix) crc ^= 0x8C;
                b >>= 1;
            }
        }
        return crc;
    }
};

// DS18B20 reads block for milliseconds; its own task keeps the sample loop on schedule.
static float dsTempC = NAN;
static volatile bool dsOk = false;
static portMUX_TYPE dsLock = portMUX_INITIALIZER_UNLOCKED;

static void dsTask(void*) {
    Ds18b20 ds(PIN_ONEWIRE);
    ds.begin();
    bool pending = ds.startConversion();   // false: no probe answered yet
    uint32_t requestedAt = millis();
    for (;;) {
        const uint32_t now = millis();
        // Read the finished conversion, then start the next. With no probe, retry slowly.
        if (now - requestedAt >= (pending ? DS18B20_CONV_MS : RETRY_PERIOD_MS)) {
            float t = NAN;
            const bool ok = pending && ds.readTempC(t);
            portENTER_CRITICAL(&dsLock);
            dsTempC = ok ? t : NAN;
            dsOk = ok;
            portEXIT_CRITICAL(&dsLock);
            pending = ds.startConversion();
            requestedAt = now;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// ============================================================================ motor current clamps
// Two ADS1115s run continuous conversions at 860 SPS, each pacing this task through its
// ALERT/RDY pin. A conversion is one I2C read, so the clamps cost little bus time. Each chip
// cycles through "slots": a run of conversions on one input. The first two after switching
// input are thrown away. Clamp inputs are differential against CT_BIAS (1.65 V) on AIN3; the
// RMS takes the mean off first, so the bias's exact value doesn't matter.
enum : uint8_t { CH_CT1, CH_CT2, CH_CT3, CH_CT4, CH_V12 };

struct CtSlot {
    uint8_t ch;
    uint16_t mux;
    uint16_t pga;
    uint16_t samples;
};

static constexpr CtSlot SLOTS_A[] = {
    {CH_CT1, ads::MUX_0_3, ads::PGA_2V048, 48},
    {CH_CT2, ads::MUX_1_3, ads::PGA_2V048, 48},
};
// The 12 V reading sits between the clamp runs, so a lost supply shows within ~60 ms.
static constexpr CtSlot SLOTS_B[] = {
    {CH_CT3, ads::MUX_0_3, ads::PGA_2V048, 48},
    {CH_V12, ads::MUX_2_G, ads::PGA_4V096, 3},
    {CH_CT4, ads::MUX_1_3, ads::PGA_2V048, 48},
    {CH_V12, ads::MUX_2_G, ads::PGA_4V096, 3},
};

struct CtDevice {
    uint8_t addr;
    int rdyPin;
    const CtSlot* slots;
    uint8_t nSlots;
    uint8_t slot = 0;
    uint16_t taken = 0;
    uint8_t discard = 0;
    bool ok = false;
    uint32_t lastRdyMs = 0;
    uint32_t retryAt = 0;
    float v12Sum = 0;     // within a 12 V slot
    uint8_t v12N = 0;
};

static CtDevice ctDev[2] = {
    {ADDR_ADS_CT_A, PIN_ADS_CT_A_RDY, SLOTS_A, uint8_t(sizeof(SLOTS_A) / sizeof(SLOTS_A[0]))},
    {ADDR_ADS_CT_B, PIN_ADS_CT_B_RDY, SLOTS_B, uint8_t(sizeof(SLOTS_B) / sizeof(SLOTS_B[0]))},
};

struct CtAccum { uint32_t n = 0; double sum = 0, sumSq = 0; };
static CtAccum ctAcc[4];

// Published to the sample loop under ctLock.
struct CtOut {
    float amps[4] = {NAN, NAN, NAN, NAN};
    float v12 = NAN;
    int8_t v12State = -1;          // -1 not measured yet, 0 lost, 1 present
    bool devOk[2] = {false, false};
};
static CtOut ctOut;
static portMUX_TYPE ctLock = portMUX_INITIALIZER_UNLOCKED;
static TaskHandle_t ctTaskHandle = nullptr;

// For DIAG: what the clamp ADCs are doing.
static volatile uint32_t ctIsr[2] = {0, 0};
static volatile uint32_t ctReads[2] = {0, 0}, ctFails[2] = {0, 0}, ctStarts[2] = {0, 0};

static void IRAM_ATTR onRdyA() {
    ctIsr[0] = ctIsr[0] + 1;
    BaseType_t woke = pdFALSE;
    if (ctTaskHandle) xTaskNotifyFromISR(ctTaskHandle, 1u << 0, eSetBits, &woke);
    portYIELD_FROM_ISR(woke);
}
static void IRAM_ATTR onRdyB() {
    ctIsr[1] = ctIsr[1] + 1;
    BaseType_t woke = pdFALSE;
    if (ctTaskHandle) xTaskNotifyFromISR(ctTaskHandle, 1u << 1, eSetBits, &woke);
    portYIELD_FROM_ISR(woke);
}

static bool ctSelect(CtDevice& d, uint8_t slot) {
    const CtSlot& s = d.slots[slot];
    d.slot = slot;
    d.taken = 0;
    d.discard = 2;
    d.v12Sum = 0;
    d.v12N = 0;
    const uint16_t cfg = s.mux | s.pga | ads::MODE_CONT | ads::DR_860 | ads::COMP_QUE_1;
    return ads::write(d.addr, ads::REG_CFG, cfg) && ads::pointTo(d.addr, ads::REG_CONV);
}

static bool ctStart(CtDevice& d) {
    // Hi_thresh MSB = 1 and Lo_thresh MSB = 0 turn ALERT/RDY into a conversion-ready pulse.
    const bool ok = ads::write(d.addr, ads::REG_LO, 0x0000) && ads::write(d.addr, ads::REG_HI, 0x8000) &&
                    ctSelect(d, 0);
    d.lastRdyMs = millis();
    return ok;
}

static void publishV12(float v) {
    portENTER_CRITICAL(&ctLock);
    ctOut.v12 = v;
    if (v < V12_LOST_V) ctOut.v12State = 0;
    else if (v >= V12_OK_V) ctOut.v12State = 1;
    else if (ctOut.v12State < 0) ctOut.v12State = 0;   // in between at start-up: not good enough yet
    portEXIT_CRITICAL(&ctLock);
}

static void ctService(CtDevice& d) {
    const int k = &d == &ctDev[0] ? 0 : 1;
    uint16_t raw;
    if (!ads::readHere(d.addr, raw)) {
        ctFails[k] = ctFails[k] + 1;
        return;
    }
    ctReads[k] = ctReads[k] + 1;
    d.lastRdyMs = millis();
    if (d.discard) { --d.discard; return; }
    const CtSlot& s = d.slots[d.slot];
    const float v = float(int16_t(raw)) * ads::lsbVolts(s.pga);
    if (s.ch == CH_V12) {
        d.v12Sum += v;
        ++d.v12N;
    } else {
        CtAccum& a = ctAcc[s.ch];
        ++a.n;
        a.sum += v;
        a.sumSq += double(v) * v;
    }
    if (++d.taken >= s.samples) {
        if (s.ch == CH_V12 && d.v12N) publishV12(d.v12Sum / d.v12N * V12_DIVIDER);
        if (!ctSelect(d, uint8_t((d.slot + 1) % d.nSlots))) d.ok = false;
    }
}

static void ctTask(void*) {
    uint32_t windowStart = millis();
    for (;;) {
        uint32_t bits = 0;
        xTaskNotifyWait(0, UINT32_MAX, &bits, pdMS_TO_TICKS(20));
        const uint32_t now = millis();
        for (int i = 0; i < 2; ++i) {
            CtDevice& d = ctDev[i];
            if (d.ok) {
                if (bits & (1u << i)) ctService(d);
                // No conversions for 200 ms: chip gone or hung. Signed, and against the time now:
                // a read just above can stamp lastRdyMs later than `now`.
                if (int32_t(millis() - d.lastRdyMs) > 200) d.ok = false;
            } else if (int32_t(now - d.retryAt) >= 0) {
                ctStarts[i] = ctStarts[i] + 1;
                d.ok = ctStart(d);
                d.retryAt = now + 1000;
            }
        }
        bool okA = ctDev[0].ok, okB = ctDev[1].ok;

        if (now - windowStart >= CT_WINDOW_MS) {
            windowStart = now;
            float amps[4];
            for (int c = 0; c < 4; ++c) {
                CtAccum& a = ctAcc[c];
                if (a.n >= 50) {
                    const double mean = a.sum / a.n;
                    const double var = a.sumSq / a.n - mean * mean;
                    amps[c] = float(sqrt(var > 0 ? var : 0)) * CT_AMPS_PER_VOLT;
                } else {
                    amps[c] = NAN;
                }
                a = CtAccum{};
            }
            portENTER_CRITICAL(&ctLock);
            for (int c = 0; c < 4; ++c) ctOut.amps[c] = amps[c];
            portEXIT_CRITICAL(&ctLock);
        }
        portENTER_CRITICAL(&ctLock);
        ctOut.devOk[0] = okA;
        ctOut.devOk[1] = okB;
        if (!okB) { ctOut.v12 = NAN; ctOut.v12State = -1; }   // can't see the 12 V supply
        if (!okA) { ctOut.amps[0] = ctOut.amps[1] = NAN; }
        if (!okB) { ctOut.amps[2] = ctOut.amps[3] = NAN; }
        portEXIT_CRITICAL(&ctLock);
    }
}

static CtOut ctSnapshot() {
    portENTER_CRITICAL(&ctLock);
    CtOut c = ctOut;
    portEXIT_CRITICAL(&ctLock);
    return c;
}

// ============================================================================ relays (motor on/off)
// The relay board is jumpered for HIGH-level trigger: GPIO high = relay on, so a reset (the
// board's 10k pull-downs) or a lost USB supply means off. A relay stays on only while the Pi
// keeps asking: RELAY_HOLD_MS after the last RELAY command it drops out, so a crashed app can't
// leave a motor running. It also drops out the moment the 12 V supply goes (the relay board
// runs from it), and stays off when the 12 V comes back: a motor never restarts by itself.
static constexpr size_t N_RELAYS = sizeof(PIN_RELAY) / sizeof(PIN_RELAY[0]);
static constexpr uint32_t RELAY_HOLD_MS = 10000;
static uint8_t relayMask = 0;        // bit i = channel i+1 is on
static uint32_t relayCmdAt = 0;

// ESP-IDF GPIO calls rather than digitalWrite: setting the level before enabling the output is
// what guarantees it can't blip high.
static void relayWrite(size_t i, bool on) {
    gpio_set_level(gpio_num_t(PIN_RELAY[i]), on ? 1 : 0);
    relayMask = on ? uint8_t(relayMask | (1u << i)) : uint8_t(relayMask & ~(1u << i));
}

static void outputLow(int pin) {
    gpio_set_level(gpio_num_t(pin), 0);   // the level first, then enable the output
    gpio_config_t io = {};
    io.pin_bit_mask = 1ULL << pin;
    io.mode = GPIO_MODE_OUTPUT;
    io.pull_up_en = GPIO_PULLUP_DISABLE;
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&io);
    gpio_set_level(gpio_num_t(pin), 0);
}

static void relaysAllOff(const char* reason) {
    for (size_t i = 0; i < N_RELAYS; ++i) {
        if (relayMask & (1u << i)) {
            relayWrite(i, false);
            JsonLine j;
            j.str("type", "relay").u32("ch", i + 1).flag("on", false).str("reason", reason);
            sendLocked(j);
        }
    }
}

static void relayCommand(const char* args) {   // "<n> ON" / "<n> OFF", already upper-case
    int ch = 0;
    char state[8] = {0};
    const bool parsed = sscanf(args, "%d %7s", &ch, state) == 2;
    const bool on = strcmp(state, "ON") == 0;
    if (!parsed || ch < 1 || ch > int(N_RELAYS) || (!on && strcmp(state, "OFF") != 0)) {
        JsonLine j;
        j.str("type", "error").str("cmd", "RELAY").str("msg", "RELAY <1..4> ON|OFF");
        sendLocked(j);
        return;
    }
    if (on) {
        const int8_t v12 = ctSnapshot().v12State;
        if (v12 != 1) {
            JsonLine j;
            j.str("type", "error").str("cmd", "RELAY").u32("ch", ch)
             .str("msg", v12 == 0 ? "12 V supply is off: the relays need it"
                                  : "12 V supply not measured (current-sense ADC U35 missing)");
            sendLocked(j);
            return;
        }
    }
    relayWrite(size_t(ch - 1), on);
    relayCmdAt = millis();
    JsonLine j;
    j.str("type", "relay").u32("ch", ch).flag("on", on);
    sendLocked(j);
}

static void relayGuards() {
    if (!relayMask) return;
    if (millis() - relayCmdAt >= RELAY_HOLD_MS) relaysAllOff("timeout");
    else if (ctSnapshot().v12State != 1) relaysAllOff("12v_lost");
}

// ============================================================================ encoder (swirl meter)
// The pulse counter decodes the quadrature in hardware (x4); the index pulse is counted in an
// interrupt.
static pcnt_unit_handle_t encUnit = nullptr;
static volatile uint32_t encIndexCount = 0;

static void IRAM_ATTR onEncIndex() { encIndexCount = encIndexCount + 1; }

static bool encoderBegin() {
    pcnt_unit_config_t uc = {};
    uc.low_limit = -30000;
    uc.high_limit = 30000;
    uc.flags.accum_count = 1;                     // keep counting past the 16-bit limits
    if (pcnt_new_unit(&uc, &encUnit) != ESP_OK) return false;
    pcnt_glitch_filter_config_t gf = {};
    gf.max_glitch_ns = 1000;
    pcnt_unit_set_glitch_filter(encUnit, &gf);

    pcnt_chan_config_t ca = {};
    ca.edge_gpio_num = PIN_ENC_A;
    ca.level_gpio_num = PIN_ENC_B;
    pcnt_channel_handle_t chA, chB;
    if (pcnt_new_channel(encUnit, &ca, &chA) != ESP_OK) return false;
    pcnt_chan_config_t cb = {};
    cb.edge_gpio_num = PIN_ENC_B;
    cb.level_gpio_num = PIN_ENC_A;
    if (pcnt_new_channel(encUnit, &cb, &chB) != ESP_OK) return false;
    pcnt_channel_set_edge_action(chA, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    pcnt_channel_set_level_action(chA, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    pcnt_channel_set_edge_action(chB, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    pcnt_channel_set_level_action(chB, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    // accum_count only works with watch points at the limits.
    pcnt_unit_add_watch_point(encUnit, uc.high_limit);
    pcnt_unit_add_watch_point(encUnit, uc.low_limit);
    if (pcnt_unit_enable(encUnit) != ESP_OK) return false;
    pcnt_unit_clear_count(encUnit);
    pcnt_unit_start(encUnit);

    pinMode(PIN_ENC_Z, INPUT);
    attachInterrupt(PIN_ENC_Z, onEncIndex, RISING);
    return true;
}

static int32_t encoderCount() {
    int c = 0;
    if (encUnit) pcnt_unit_get_count(encUnit, &c);
    return c;
}

// ============================================================================ steppers
// STEP/DIR/ENABLE go out through a 74LVC8T245 at 5 V to two external drivers. Pulses come from a
// 40 kHz timer interrupt with a phase accumulator per axis (up to 10,000 steps/s, pulses at
// least 50 us wide). A move stops when its limit switch closes; HOME runs toward the switch and
// zeroes the position there. After a HOME the firmware knows which way the switch lies, and won't
// drive further into it.
//
// ENABLE is passed through as a raw level (ENA command): at boot all three outputs are low. With
// the driver's +5V inputs on pin 1 (common anode), a low output switches its opto-coupler on —
// StepperOnline drivers then read ENA as "disabled". Check the driver's manual before relying on it.
static constexpr uint32_t STEP_TICK_HZ = 40000;
static constexpr float STEP_MAX_HZ = 10000.0f;
static hw_timer_t* stepTimer = nullptr;
static bool stepTimerRunning = false;   // timerStart/Stop complain (on the link UART) if repeated

enum : uint8_t { END_NONE, END_DONE, END_LIMIT, END_STOP, END_TRAVEL };

struct Axis {
    int stepPin, dirPin, enPin, limPin;
    volatile int32_t pos = 0;
    volatile int32_t remaining = 0;      // steps left in a MOVE
    volatile int32_t homeBudget = 0;     // steps left before a HOME gives up
    volatile uint32_t phase = 0, inc = 0;
    volatile bool stepHigh = false;
    volatile int8_t dir = 0;             // +1/-1 while moving, 0 idle
    volatile bool homing = false;
    volatile bool limHighActive = false; // LIMPOL: false = the switch reads LOW when reached
    volatile bool lastLim = false;
    volatile int8_t homeDir = 0;         // the side the switch is on, once a HOME has run
    volatile uint8_t endReason = END_NONE;
};
static Axis axes[2];

static inline bool IRAM_ATTR axisLimit(const Axis& a) {
    return (gpio_ll_get_level(&GPIO, gpio_num_t(a.limPin)) != 0) == a.limHighActive;
}

static void IRAM_ATTR onStepTick() {
    for (Axis& a : axes) {
        if (a.dir == 0) continue;
        const bool lim = axisLimit(a);
        const bool towardSwitch = a.homeDir != 0 && a.dir == a.homeDir;
        if (lim && (a.homing || !a.lastLim || towardSwitch)) {
            gpio_ll_set_level(&GPIO, gpio_num_t(a.stepPin), 0);
            a.stepHigh = false;
            if (a.homing) a.pos = 0;
            a.dir = 0;
            a.endReason = END_LIMIT;
            a.lastLim = lim;
            continue;
        }
        a.lastLim = lim;
        const uint32_t before = a.phase;
        a.phase += a.inc;
        if (a.phase >= before) continue;               // no wrap: no edge this tick
        if (!a.stepHigh) {
            gpio_ll_set_level(&GPIO, gpio_num_t(a.stepPin), 1);
            a.stepHigh = true;
            continue;
        }
        gpio_ll_set_level(&GPIO, gpio_num_t(a.stepPin), 0);
        a.stepHigh = false;
        a.pos = a.pos + a.dir;
        if (a.homing) {
            a.homeBudget = a.homeBudget - 1;
            if (a.homeBudget <= 0) { a.dir = 0; a.endReason = END_TRAVEL; }
        } else {
            a.remaining = a.remaining - 1;
            if (a.remaining <= 0) { a.dir = 0; a.endReason = END_DONE; }
        }
    }
}

static void steppersBegin() {
    for (int i = 0; i < 2; ++i) {
        Axis& a = axes[i];
        a.stepPin = PIN_STEP[i];
        a.dirPin = PIN_DIR[i];
        a.enPin = PIN_EN[i];
        a.limPin = PIN_LIMIT[i];
        pinMode(a.limPin, INPUT);
    }
    stepTimer = timerBegin(1000000);                       // 1 MHz timebase
    timerAttachInterrupt(stepTimer, &onStepTick);
    timerAlarm(stepTimer, 1000000 / STEP_TICK_HZ, true, 0);
    timerStop(stepTimer);                                 // runs only while something moves
    stepTimerRunning = false;
}

static bool anyMoving() { return axes[0].dir != 0 || axes[1].dir != 0; }

static void axisStart(int i, int32_t steps, float hz, bool homing, int8_t homeDir, int32_t budget) {
    Axis& a = axes[i];
    a.dir = 0;                                            // the ISR leaves an idle axis alone
    const int8_t d = homing ? homeDir : (steps < 0 ? -1 : 1);
    gpio_set_level(gpio_num_t(a.dirPin), d > 0 ? 1 : 0);
    a.inc = uint32_t(double(hz) * 2.0 / STEP_TICK_HZ * 4294967296.0);   // two edges per step
    a.phase = 0;
    a.stepHigh = false;
    a.remaining = homing ? 0 : (steps < 0 ? -steps : steps);
    a.homing = homing;
    a.homeBudget = budget;
    if (homing) a.homeDir = homeDir;
    a.lastLim = axisLimit(a);
    a.endReason = END_NONE;
    a.dir = d;                                            // last: arms the axis
    if (!stepTimerRunning) {
        timerStart(stepTimer);
        stepTimerRunning = true;
    }
}

static void axisStop(int i) {
    Axis& a = axes[i];
    if (a.dir == 0) return;
    a.dir = 0;
    gpio_set_level(gpio_num_t(a.stepPin), 0);
    a.stepHigh = false;
    a.endReason = END_STOP;
}

static void stepperService() {
    for (int i = 0; i < 2; ++i) {
        Axis& a = axes[i];
        const uint8_t why = a.endReason;
        if (why == END_NONE) continue;
        a.endReason = END_NONE;
        static const char* const NAMES[] = {"", "done", "limit", "stop", "travel"};
        JsonLine j;
        j.str("type", "move").u32("axis", i + 1).i32("pos", a.pos).str("reason", NAMES[why]);
        sendLocked(j);
    }
    if (stepTimerRunning && !anyMoving()) {
        timerStop(stepTimer);
        stepTimerRunning = false;
    }
}

static void sendError(const char* cmd, const char* msg) {
    JsonLine j;
    j.str("type", "error").str("cmd", cmd).str("msg", msg);
    sendLocked(j);
}

static void sendOk(const char* cmd) {
    JsonLine j;
    j.str("type", "ok").str("cmd", cmd);
    sendLocked(j);
}

static void stepperCommand(const char* cmd, const char* args) {
    int axis = 0;
    if (strcmp(cmd, "STOP") == 0) {
        if (sscanf(args, "%d", &axis) == 1) {
            if (axis < 1 || axis > 2) return sendError(cmd, "STOP [1-2]");
            axisStop(axis - 1);
        } else {
            axisStop(0);
            axisStop(1);
        }
        return;   // the "move" line reports the stop
    }
    if (strcmp(cmd, "ENA") == 0) {
        int level = -1;
        if (sscanf(args, "%d %d", &axis, &level) != 2 || axis < 1 || axis > 2 || (level != 0 && level != 1))
            return sendError(cmd, "ENA <1-2> <0|1>");
        gpio_set_level(gpio_num_t(PIN_EN[axis - 1]), level);
        return sendOk(cmd);
    }
    if (strcmp(cmd, "LIMPOL") == 0) {
        char pol[8] = {0};
        if (sscanf(args, "%d %7s", &axis, pol) != 2 || axis < 1 || axis > 2 ||
            (strcmp(pol, "LOW") != 0 && strcmp(pol, "HIGH") != 0))
            return sendError(cmd, "LIMPOL <1-2> LOW|HIGH");
        axes[axis - 1].limHighActive = strcmp(pol, "HIGH") == 0;
        return sendOk(cmd);
    }
    if (strcmp(cmd, "MOVE") == 0) {
        long steps = 0;
        float hz = 0;
        if (sscanf(args, "%d %ld %f", &axis, &steps, &hz) != 3 || axis < 1 || axis > 2 || steps == 0 ||
            labs(steps) > 10000000L || !(hz >= 1.0f && hz <= STEP_MAX_HZ))
            return sendError(cmd, "MOVE <1-2> <steps, not 0> <1..10000 Hz>");
        Axis& a = axes[axis - 1];
        const int8_t d = steps < 0 ? -1 : 1;
        if (a.homeDir != 0 && d == a.homeDir && axisLimit(a))
            return sendError(cmd, "already at the limit switch in that direction");
        axisStart(axis - 1, int32_t(steps), hz, false, 0, 0);
        return sendOk(cmd);
    }
    if (strcmp(cmd, "HOME") == 0) {
        int dir = 0;
        float hz = 0;
        long budget = 200000;
        const int n = sscanf(args, "%d %d %f %ld", &axis, &dir, &hz, &budget);
        if (n < 3 || axis < 1 || axis > 2 || (dir != 1 && dir != -1) || !(hz >= 1.0f && hz <= STEP_MAX_HZ) ||
            budget < 1 || budget > 10000000L)
            return sendError(cmd, "HOME <1-2> <+1|-1> <1..10000 Hz> [max steps]");
        axisStart(axis - 1, 0, hz, true, int8_t(dir), int32_t(budget));
        return sendOk(cmd);
    }
}

// ============================================================================ status LED
static void ledService(uint16_t flags) {
    static uint32_t at = 0;
    static bool on = false;
    // A slow heartbeat when the sensors that matter answer; quick blinks when something's missing.
    const uint32_t period = (flags & (F_HSC | F_ADS | F_V12)) ? 125 : 500;
    if (millis() - at >= period) {
        at = millis();
        on = !on;
        gpio_set_level(gpio_num_t(PIN_STATUS_LED), on ? 1 : 0);
    }
}

// ============================================================================ inventory / commands
static bool hscSeen = false, sdpOk = false, adsOk = false, encOk = false, piLinkOk = false;
static uint16_t sdpFailStreak = 0;

static void sendInventory(const char* type) {
    const CtOut c = ctSnapshot();
    char ct[24];
    snprintf(ct, sizeof(ct), "[%s,%s]", c.devOk[0] ? "true" : "false", c.devOk[1] ? "true" : "false");
    JsonLine j;
    j.str("type", type)
     .str("fw", FW_VERSION)
     .str("board", BOARD_NAME)
     .str("chip", CONFIG_IDF_TARGET)
     .u32("hz", 1000 / samplePeriodMs)
     .flag("hsc", hscSeen)
     .flag("sdp", sdpOk)
     .flag("ads", adsOk)
     .raw("ct", ct)
     .str("env", ambient().name())
     .str("env_src", envRemote.kind != EnvKind::None ? "remote" : "board")
     .str("env_board", envBoard.name())
     .str("env_remote", envRemote.name())
     .flag("ds18b20", dsOk)
     .flag("enc", encOk)
     .num("v12", c.v12, 2)
     .u32("relays", N_RELAYS)
     .u32("rly", relayMask)
     .u32("steppers", 2)
     .flag("i2c_link", piLinkOk)          // the backup link's slave started
     .flag("i2c_active", pilink::active()) // and the Pi is reading it
     .u32("i2c_hz", 1000 / piPeriodMs);
    sendLocked(j);
}

// I2C scan, for bring-up: one line listing the addresses that answer. SDA stuck low makes every
// address "answer", so the list stops at 16. Sampling pauses while it runs (~0.1 s).
static void sendScan() {
    char list[96];
    size_t n = 0;
    int found = 0;
    list[n++] = '[';
    for (uint8_t a = 0x08; a < 0x78 && found < 16; ++a) {
        if (!i2cProbe(a)) continue;
        n += snprintf(list + n, sizeof(list) - n, "%s%u", found++ ? "," : "", a);
    }
    snprintf(list + n, sizeof(list) - n, "]");
    JsonLine j;
    j.str("type", "scan").str("bus", "main").raw("addr", list).flag("full", found >= 16);
    sendLocked(j);
    JsonLine done;
    done.str("type", "scan_done").u32("mux", 0);
    sendLocked(done);
}

static void handleCommand(char* cmd, uint8_t src) {   // src: the LinkId it arrived on
    for (char* p = cmd; *p; ++p) *p = toupper(*p);
    char* args = strchr(cmd, ' ');
    if (args) *args++ = 0;
    else args = cmd + strlen(cmd);

    if (strcmp(cmd, "PING") == 0) {
        JsonLine j;
        j.str("type", "pong").str("fw", FW_VERSION);
        sendLocked(j);
    } else if (strcmp(cmd, "INFO") == 0) {
        sendInventory("info");
    } else if (strcmp(cmd, "SCAN") == 0) {
        sendScan();
    } else if (strcmp(cmd, "RELAY") == 0) {
        relayCommand(args);
    } else if (strcmp(cmd, "RATE") == 0) {
        // Each link has its own rate: I2C carries ~20 frames per sample, so it runs slower.
        const int hz = atoi(args);
        const bool pi = src == LINK_PI;
        if (hz >= 1 && hz <= (pi ? 20 : 100)) {
            (pi ? piPeriodMs : samplePeriodMs) = 1000 / hz;
            JsonLine j;
            j.str("type", "ok").str("cmd", "RATE").u32("hz", hz).str("link", pi ? "i2c" : "usb");
            sendLocked(j);
        } else {
            sendError("RATE", pi ? "RATE must be 1..20 on the I2C link" : "RATE must be 1..100");
        }
    } else if (strcmp(cmd, "ENC") == 0) {
        if (strcmp(args, "ZERO") != 0) return sendError("ENC", "ENC ZERO");
        if (encUnit) pcnt_unit_clear_count(encUnit);
        encIndexCount = 0;
        sendOk("ENC");
    } else if (strcmp(cmd, "MOVE") == 0 || strcmp(cmd, "HOME") == 0 || strcmp(cmd, "STOP") == 0 ||
               strcmp(cmd, "ENA") == 0 || strcmp(cmd, "LIMPOL") == 0) {
        stepperCommand(cmd, args);
    } else if (strcmp(cmd, "DIAG") == 0) {
        // Bring-up help: the clamp ADCs' interrupts, reads and restarts, and their RDY pins.
        char buf[200];
        snprintf(buf, sizeof(buf),
                 "{\"isr\":[%lu,%lu],\"reads\":[%lu,%lu],\"fails\":[%lu,%lu],\"starts\":[%lu,%lu],"
                 "\"ok\":[%d,%d],\"rdy_pin\":[%d,%d]}",
                 (unsigned long)ctIsr[0], (unsigned long)ctIsr[1], (unsigned long)ctReads[0],
                 (unsigned long)ctReads[1], (unsigned long)ctFails[0], (unsigned long)ctFails[1],
                 (unsigned long)ctStarts[0], (unsigned long)ctStarts[1], int(ctDev[0].ok), int(ctDev[1].ok),
                 digitalRead(PIN_ADS_CT_A_RDY), digitalRead(PIN_ADS_CT_B_RDY));
        // And the I2C backup link: frames read, commands, rejected writes, resends, overflow.
        const pilink::Stats ps = pilink::stats();
        char pbuf[176];
        snprintf(pbuf, sizeof(pbuf),
                 "{\"started\":%s,\"active\":%s,\"reads\":%lu,\"commands\":%lu,\"bad_writes\":%lu,"
                 "\"rewinds\":%lu,\"lost_bytes\":%lu,\"hz\":%lu}",
                 piLinkOk ? "true" : "false", pilink::active() ? "true" : "false",
                 (unsigned long)ps.reads, (unsigned long)ps.commands, (unsigned long)ps.badWrites,
                 (unsigned long)ps.rewinds, (unsigned long)ps.lostBytes, (unsigned long)(1000 / piPeriodMs));
        JsonLine j;
        j.str("type", "diag").raw("ct", buf).raw("i2c", pbuf);
        sendLocked(j);
    } else if (strcmp(cmd, "REBOOT") == 0) {
        relaysAllOff("reboot");
        axisStop(0);
        axisStop(1);
        sendOk("REBOOT");
        Link.flush();
        delay(50);
        esp_restart();
    } else {
        sendError(cmd, "unknown command");
    }
}

static void pollCommands() {
    static char buf[96];
    static size_t len = 0;
    while (Link.available()) {
        const char c = char(Link.read());
        if (c == '\n' || c == '\r') {
            if (len) { buf[len] = 0; handleCommand(buf, LINK_USB); len = 0; }
        } else if (len < sizeof(buf) - 1) {
            buf[len++] = c;
        }
    }
    char cmd[pilink::CMD_MAX + 1];   // the I2C link delivers whole commands
    while (pilink::takeCommand(cmd, sizeof(cmd))) handleCommand(cmd, LINK_PI);
}

// ============================================================================ setup / loop
static uint32_t nextSampleAt = 0;
static uint32_t nextPiSampleAt = 0;
static uint32_t lastEnvAt = 0;
static uint32_t lastRetryAt = 0;
static uint32_t seq = 0;
static float iatV = NAN, v33V = NAN;   // the MAF thermistor and 3.3 V rail, read at 1 Hz

void setup() {
    // UART0 is the Pi link: a driver's log line landing in the middle of a JSON line would break
    // it. (The ROM bootloader's lines at 115200 baud after a reset can't be stopped; the Pi
    // skips anything that isn't JSON.)
    esp_log_level_set("*", ESP_LOG_NONE);

    // Outputs that move things go low before anything else runs.
    for (int pin : PIN_RELAY) outputLow(pin);
    for (int i = 0; i < 2; ++i) {
        outputLow(PIN_STEP[i]);
        outputLow(PIN_DIR[i]);
        outputLow(PIN_EN[i]);
    }
    relayMask = 0;
    outputLow(PIN_STATUS_LED);

    linkLock = xSemaphoreCreateMutex();
    Link.setTxBufferSize(4096);   // a sample line is ~450 bytes; never stall the loop
    Link.setRxBufferSize(512);
    Link.begin(LINK_BAUD);
    delay(50);
    // The backup link next, so a Pi already polling it is "active" in time for the boot line.
    piLinkOk = pilink::begin(PIN_PI_SDA, PIN_PI_SCL, PI_I2C_ADDR);

    i2cBusRecover();
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_HZ);
    Wire.setTimeOut(20);

    hscSeen = readHsc().ok;
    sdpOk = sdpBegin();
    uint16_t cfg;
    adsOk = ads::read(ADDR_ADS_MAF, ads::REG_CFG, cfg);
    envBoard.begin();
    envRemote.begin();
    envBoard.read();
    envRemote.read();

    // The clamp ADCs: their task first, then the interrupts that feed it.
    xTaskCreatePinnedToCore(ctTask, "ct", 4096, nullptr, 5, &ctTaskHandle, 0);
    pinMode(PIN_ADS_CT_A_RDY, INPUT_PULLUP);
    pinMode(PIN_ADS_CT_B_RDY, INPUT_PULLUP);
    attachInterrupt(PIN_ADS_CT_A_RDY, onRdyA, FALLING);
    attachInterrupt(PIN_ADS_CT_B_RDY, onRdyB, FALLING);

    xTaskCreatePinnedToCore(dsTask, "ds18b20", 4096, nullptr, 1, nullptr, 0);
    encOk = encoderBegin();
    steppersBegin();

    delay(1000);   // the first DS18B20 reading, 12 V and clamp windows
    sendInventory("boot");
    nextSampleAt = lastEnvAt = lastRetryAt = millis();
}

void loop() {
    pollCommands();
    relayGuards();
    stepperService();

    const uint32_t now = millis();
    if (int32_t(now - nextSampleAt) < 0) return;
    nextSampleAt += samplePeriodMs;
    if (int32_t(now - nextSampleAt) > int32_t(5 * samplePeriodMs))
        nextSampleAt = now + samplePeriodMs;   // fell badly behind: resync rather than burst

    uint16_t flags = 0;

    // --- Honeywell (test pressure)
    const HscReading h = readHsc();
    if (h.ok) hscSeen = true;
    else flags |= F_HSC;

    // --- SDP810 (pitot)
    float sdpPa = NAN;
    if (sdpOk && readSdp(sdpPa)) {
        sdpFailStreak = 0;
    } else {
        flags |= F_SDP;
        if (++sdpFailStreak >= 50) { sdpOk = sdpBegin(); sdpFailStreak = 0; }
    }

    // --- the MAF's ADS1115: signal and 5 V reference every sample
    float mafV = NAN, v5 = NAN;
    if (adsOk) {
        const bool a = ads::single(ADDR_ADS_MAF, ads::MUX_0_G, ads::PGA_4V096, mafV);
        const bool b = ads::single(ADDR_ADS_MAF, ads::MUX_1_G, ads::PGA_4V096, v5);
        if (a) mafV *= MAF_DIVIDER; else mafV = NAN;
        if (b) v5 *= V5_DIVIDER; else v5 = NAN;
        if (!a || !b) flags |= F_ADS;
    } else {
        flags |= F_ADS;
    }

    // --- 1 Hz: air sensors, the MAF thermistor and the 3.3 V rail
    if (now - lastEnvAt >= ENV_PERIOD_MS) {
        lastEnvAt = now;
        envBoard.read();
        envRemote.read();
        if (adsOk) {
            if (!ads::single(ADDR_ADS_MAF, ads::MUX_2_G, ads::PGA_4V096, iatV)) iatV = NAN;
            if (!ads::single(ADDR_ADS_MAF, ads::MUX_3_G, ads::PGA_4V096, v33V)) v33V = NAN;
        } else {
            iatV = v33V = NAN;
        }
    }
    const EnvSensor& amb = ambient();
    if (amb.kind == EnvKind::None) flags |= F_ENV;
    else if (amb.kind == EnvKind::BMP280) flags |= F_NO_RH;

    // --- re-probe anything missing (plugging things in on the bench is normal)
    if (now - lastRetryAt >= RETRY_PERIOD_MS) {
        lastRetryAt = now;
        uint16_t c;
        if (!adsOk) adsOk = ads::read(ADDR_ADS_MAF, ads::REG_CFG, c);
        if (envBoard.kind == EnvKind::None) envBoard.begin();
        if (envRemote.kind == EnvKind::None) envRemote.begin();
    }

    const CtOut ct = ctSnapshot();
    if (!ct.devOk[0] || !ct.devOk[1]) flags |= F_CT;
    if (ct.v12State != 1) flags |= F_V12;

    float tStr;
    bool dsGood;
    portENTER_CRITICAL(&dsLock);
    tStr = dsTempC;
    dsGood = dsOk;
    portEXIT_CRITICAL(&dsLock);
    if (!dsGood) flags |= F_DS18;

    const uint32_t lim = (digitalRead(PIN_LIMIT[0]) ? 1u : 0u) | (digitalRead(PIN_LIMIT[1]) ? 2u : 0u);
    const uint32_t mov = (axes[0].dir ? 1u : 0u) | (axes[1].dir ? 2u : 0u);

    JsonLine j;
    j.u32("seq", ++seq)
     .u32("ms", now)
     .num("hsc0", h.ok ? h.pa : NAN, 1)
     .num("sdp", sdpPa, 3)
     .num("maf_v", mafV, 4)
     .num("v5", v5, 3)
     .num("iat_v", iatV, 4)
     .num("v33", v33V, 3)
     .num("baro", amb.baroPa, 1)
     .num("t_amb", amb.tempC, 2)
     .num("rh", amb.rh, 1)
     .num("t_brd", envBoard.tempC, 2)
     .num("t_str", tStr, 2)
     .num("ct1", ct.amps[0], 2)
     .num("ct2", ct.amps[1], 2)
     .num("ct3", ct.amps[2], 2)
     .num("ct4", ct.amps[3], 2)
     .num("v12", ct.v12, 2)
     .u32("rly", relayMask)
     .u32("lim", lim)
     .i32("enc", encoderCount())
     .u32("encz", encIndexCount)
     .i32("pos1", axes[0].pos)
     .i32("pos2", axes[1].pos)
     .u32("mov", mov)
     .u32("st0", h.status)
     .u32("flags", flags);

    // USB gets every sample. I2C gets the one nearest each of its own periods, and only while the
    // Pi is reading it: a backlog of old samples is no use to anyone.
    uint8_t to = LINK_USB;
    if (pilink::active() && int32_t(now + samplePeriodMs / 2 - nextPiSampleAt) >= 0) {
        to |= LINK_PI;
        nextPiSampleAt += piPeriodMs;
        if (int32_t(now - nextPiSampleAt) > int32_t(piPeriodMs)) nextPiSampleAt = now + piPeriodMs;
    }
    sendSample(j, to);

    ledService(flags);
}
