// PiLink: the I2C backup link to the Raspberry Pi. Protocol and rationale: pilink.h.
//
// Register setup follows ESP-IDF 5.5's own slave driver (esp_driver_i2c/i2c_slave.c,
// i2c_new_slave_device): stretching off, auto-start on, SDA sample/hold 10 clocks. That driver
// can't be used here: it would want I2C1 through the IDF bus manager, and it has no hook to load
// the next frame the instant a read ends. This file drives the registers directly, as Arduino's
// own slave (esp32-hal-i2c-slave.c) does.

#include "pilink.h"

#include <Arduino.h>
#include <string.h>

#include <driver/gpio.h>
#include <esp_attr.h>
#include <esp_intr_alloc.h>
#include <esp_private/periph_ctrl.h>
#include <esp_random.h>
#include <esp_rom_gpio.h>
#include <freertos/FreeRTOS.h>
#include <hal/i2c_ll.h>
#include <soc/gpio_sig_map.h>
#include <soc/i2c_struct.h>

namespace pilink {
namespace {

constexpr uint32_t RING = 8192;                   // output buffer, bytes (a power of two)
constexpr TickType_t ACTIVE_TICKS = pdMS_TO_TICKS(2000);
constexpr int CMD_SLOTS = 8;

i2c_dev_t* const dev = &I2C1;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
intr_handle_t intrHandle = nullptr;

// Output stream. Positions count bytes since boot; ring[pos % RING] holds byte pos.
uint8_t ring[RING];
volatile uint32_t head = 0;      // where the next byte goes
volatile uint32_t tail = 0;      // the oldest byte still held: the furthest back a resend can go
volatile uint32_t sendPos = 0;   // where the next frame starts
uint16_t bootId = 0;
uint8_t frame[FRAME_LEN];

// Writes from the Pi, gathered until the STOP; complete commands wait here for the loop.
uint8_t rxBuf[40];
volatile uint8_t rxLen = 0;
char cmdSlots[CMD_SLOTS][CMD_MAX + 1];
volatile uint8_t cmdHead = 0, cmdTail = 0;

volatile TickType_t lastReadTick = 0;
volatile bool everRead = false;
volatile Stats st = {};

// Changes on every start: survives a software reset (so it can count), and is power-up noise
// after a power cycle.
RTC_NOINIT_ATTR uint32_t rtcBootSeed;

IRAM_ATTR uint16_t crc16(const uint8_t* p, size_t n) {   // CRC-16/CCITT-FALSE
    uint16_t c = 0xFFFF;
    while (n--) {
        c ^= uint16_t(*p++) << 8;
        for (int i = 0; i < 8; ++i) c = (c & 0x8000) ? uint16_t((c << 1) ^ 0x1021) : uint16_t(c << 1);
    }
    return c;
}

IRAM_ATTR uint8_t crc8(const uint8_t* p, size_t n) {     // poly 0x31, init 0xFF (Sensirion's)
    uint8_t c = 0xFF;
    while (n--) {
        c ^= *p++;
        for (int i = 0; i < 8; ++i) c = (c & 0x80) ? uint8_t((c << 1) ^ 0x31) : uint8_t(c << 1);
    }
    return c;
}

// Put the frame starting at sendPos in the transmit FIFO. Called with `mux` held.
IRAM_ATTR void loadFrame() {
    i2c_ll_txfifo_rst(dev);
    if (int32_t(sendPos - tail) < 0) sendPos = tail;
    const uint32_t avail = head - sendPos;
    const uint8_t n = avail > FRAME_DATA ? FRAME_DATA : uint8_t(avail);
    frame[0] = MAGIC;
    frame[1] = uint8_t(bootId);
    frame[2] = uint8_t(bootId >> 8);
    frame[3] = uint8_t(sendPos);
    frame[4] = uint8_t(sendPos >> 8);
    frame[5] = uint8_t(n | (avail > n ? 0x80 : 0));
    for (uint8_t i = 0; i < FRAME_DATA; ++i)
        frame[FRAME_HEAD + i] = i < n ? ring[(sendPos + i) & (RING - 1)] : 0;
    const uint16_t c = crc16(frame, FRAME_LEN - 2);
    frame[FRAME_LEN - 2] = uint8_t(c);
    frame[FRAME_LEN - 1] = uint8_t(c >> 8);
    i2c_ll_write_txfifo(dev, frame, FRAME_LEN);
    sendPos = sendPos + n;
}

// A write from the Pi has ended. Called with `mux` held.
IRAM_ATTR void handleWrite(const uint8_t* b, uint8_t n) {
    if (n < 2 || crc8(b, n - 1) != b[n - 1]) {
        st.badWrites = st.badWrites + 1;
        return;
    }
    if (b[0] == MSG_COMMAND) {
        const uint8_t len = b[1];
        if (len == 0 || len > CMD_MAX || n != len + 3) {
            st.badWrites = st.badWrites + 1;
            return;
        }
        const uint8_t next = uint8_t((cmdHead + 1) % CMD_SLOTS);
        if (next == cmdTail) return;                 // the loop is 8 commands behind: drop this one
        memcpy(cmdSlots[cmdHead], b + 2, len);
        cmdSlots[cmdHead][len] = 0;
        cmdHead = next;
        st.commands = st.commands + 1;
    } else if (b[0] == MSG_REWIND && n == 4) {
        // The 16-bit offset names the latest position at or before `head` with those low bits.
        const uint16_t off = uint16_t(b[1] | (b[2] << 8));
        const uint32_t h = head;
        uint32_t pos = h - uint16_t(uint16_t(h) - off);
        if (int32_t(pos - tail) < 0) pos = tail;
        sendPos = pos;
        st.rewinds = st.rewinds + 1;
        loadFrame();                                 // the Pi's next read gets the resend
    } else {
        st.badWrites = st.badWrites + 1;
    }
}

IRAM_ATTR void isr(void*) {
    uint32_t status = 0;
    i2c_ll_get_intr_mask(dev, &status);
    i2c_ll_clear_intr_mask(dev, status);
    if (!status) return;
    const bool masterRead = dev->sr.slave_rw;

    uint32_t cnt = 0;
    i2c_ll_get_rxfifo_cnt(dev, &cnt);
    uint8_t len = rxLen;
    while (cnt) {
        uint8_t tmp[32];
        const uint8_t k = cnt > sizeof(tmp) ? uint8_t(sizeof(tmp)) : uint8_t(cnt);
        i2c_ll_read_rxfifo(dev, tmp, k);
        for (uint8_t i = 0; i < k; ++i)
            if (len < sizeof(rxBuf)) rxBuf[len++] = tmp[i];
        cnt -= k;
    }
    rxLen = len;

    if (status & I2C_INTR_SLV_COMPLETE) {            // a STOP: the transaction is over
        portENTER_CRITICAL_ISR(&mux);
        if (masterRead) {
            st.reads = st.reads + 1;
            lastReadTick = xTaskGetTickCountFromISR();
            everRead = true;
            loadFrame();
        } else if (rxLen) {
            handleWrite(rxBuf, rxLen);
        }
        rxLen = 0;
        portEXIT_CRITICAL_ISR(&mux);
    }
}

void attachPin(int pin, uint32_t signal) {
    gpio_set_level(gpio_num_t(pin), 1);
    gpio_config_t io = {};
    io.pin_bit_mask = 1ULL << pin;
    io.mode = GPIO_MODE_INPUT_OUTPUT_OD;
    io.pull_up_en = GPIO_PULLUP_ENABLE;      // ~45k: keeps an unconnected link quiet; the Pi's 1.8k do the work
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&io);
    esp_rom_gpio_connect_out_signal(pin, signal, false, false);
    esp_rom_gpio_connect_in_signal(pin, signal, false);
}

}  // namespace

bool begin(int sdaPin, int sclPin, uint8_t address) {
    rtcBootSeed = rtcBootSeed * 1103515245u + 12345u + esp_random();
    bootId = uint16_t(rtcBootSeed >> 16);

    PERIPH_RCC_ATOMIC() {
        i2c_ll_enable_bus_clock(1, true);
        i2c_ll_reset_register(1);
    }
    i2c_ll_enable_controller_clock(dev, true);
    i2c_ll_disable_intr_mask(dev, I2C_LL_INTR_MASK);
    i2c_ll_clear_intr_mask(dev, I2C_LL_INTR_MASK);

    // As i2c_hal_slave_init() + i2c_new_slave_device() in ESP-IDF 5.5:
    i2c_ll_set_mode(dev, I2C_BUS_MODE_SLAVE);
    i2c_ll_enable_pins_open_drain(dev, true);
    i2c_ll_enable_arbitration(dev, false);
    i2c_ll_set_data_mode(dev, I2C_DATA_MODE_MSB_FIRST, I2C_DATA_MODE_MSB_FIRST);
    i2c_ll_enable_fifo_mode(dev, true);
    i2c_ll_slave_enable_dual_addressing_mode(dev, false);
    i2c_ll_set_source_clk(dev, I2C_CLK_SRC_XTAL);
    i2c_ll_set_slave_addr(dev, address, false);
    i2c_ll_set_txfifo_empty_thr(dev, 4);             // unused: frames never need a refill
    i2c_ll_set_rxfifo_full_thr(dev, 24);             // drain long writes before the FIFO fills
    i2c_ll_set_sda_timing(dev, 10, 10);
    i2c_ll_set_tout(dev, I2C_LL_MAX_TIMEOUT);
    i2c_ll_master_set_filter(dev, 3);                // ignore glitches under ~75 ns on the wires
    i2c_ll_slave_enable_scl_stretch(dev, false);     // never stretch: see pilink.h
    i2c_ll_slave_enable_auto_start(dev, true);
    i2c_ll_txfifo_rst(dev);
    i2c_ll_rxfifo_rst(dev);
    i2c_ll_update(dev);

    attachPin(sclPin, I2CEXT1_SCL_OUT_IDX);
    attachPin(sdaPin, I2CEXT1_SDA_OUT_IDX);

    portENTER_CRITICAL(&mux);
    loadFrame();                                     // an empty frame for the first read
    portEXIT_CRITICAL(&mux);

    if (esp_intr_alloc(ETS_I2C_EXT1_INTR_SOURCE, ESP_INTR_FLAG_LOWMED, isr, nullptr, &intrHandle) != ESP_OK)
        return false;
    i2c_ll_enable_intr_mask(dev, I2C_INTR_SLV_COMPLETE | I2C_INTR_SLV_RXFIFO_WM);
    return true;
}

bool active() {
    return everRead && (xTaskGetTickCount() - lastReadTick) < ACTIVE_TICKS;
}

void write(const char* data, size_t len) {
    if (!len || len > RING / 2 || !active()) return;
    portENTER_CRITICAL(&mux);
    const uint32_t h = head;
    const uint32_t newHead = h + uint32_t(len);
    if (int32_t(newHead - tail) > int32_t(RING)) {   // the Pi is a whole buffer behind
        const uint32_t newTail = newHead - RING;
        if (int32_t(newTail - sendPos) > 0) st.lostBytes = st.lostBytes + (newTail - sendPos);
        tail = newTail;
    }
    for (size_t i = 0; i < len; ++i) ring[(h + i) & (RING - 1)] = uint8_t(data[i]);
    head = newHead;
    portEXIT_CRITICAL(&mux);
}

size_t takeCommand(char* buf, size_t cap) {
    if (!cap) return 0;
    size_t n = 0;
    portENTER_CRITICAL(&mux);
    if (cmdTail != cmdHead) {
        n = strnlen(cmdSlots[cmdTail], CMD_MAX);
        if (n >= cap) n = cap - 1;
        memcpy(buf, cmdSlots[cmdTail], n);
        cmdTail = uint8_t((cmdTail + 1) % CMD_SLOTS);
    }
    portEXIT_CRITICAL(&mux);
    buf[n] = 0;
    return n;
}

Stats stats() {
    portENTER_CRITICAL(&mux);
    Stats s;
    s.reads = st.reads;
    s.commands = st.commands;
    s.badWrites = st.badWrites;
    s.rewinds = st.rewinds;
    s.lostBytes = st.lostBytes;
    portEXIT_CRITICAL(&mux);
    return s;
}

}  // namespace pilink
