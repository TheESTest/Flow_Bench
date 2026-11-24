/*
 * PiLink: the backup link to the Raspberry Pi over I2C.
 *
 * The USB link (UART0 -> CP2102N) is the main one. This one carries the same lines, so the Pi
 * keeps getting data and can keep sending commands if the USB cable or connector fails.
 *
 * The ESP32 is the I2C slave on its second controller (I2C1), on pins of its own: the sensor
 * bus on I2C0 stays the ESP32's alone. The Pi is the master and does all the asking.
 *
 * The slave never stretches the clock. The Pi 4's I2C controller mishandles clock stretching
 * (Raspberry Pi's I2C white paper says so of every model before the Pi 5), so the ESP32 keeps
 * the answer to the next read already in its transmit FIFO, and the Pi reads a fixed-size
 * frame each time.
 *
 * Read (Pi <- ESP32), always FRAME_LEN = 32 bytes:
 *   [0]      0xA5
 *   [1..2]   boot id, little-endian: changes every time the ESP32 starts
 *   [3..4]   stream offset of the first data byte, low 16 bits, little-endian
 *   [5]      data length n (0..24); bit 7 set: more data is waiting, read again now
 *   [6..29]  data: the next n bytes of the output stream (the same JSON lines as USB)
 *   [30..31] CRC-16/CCITT-FALSE of bytes 0..29, little-endian
 *
 * Write (Pi -> ESP32), one message per write, CRC-8 (poly 0x31, init 0xFF) of the bytes before it:
 *   0x01 n text... crc     a command line, n <= 28, no newline
 *   0x02 lo hi crc         resend from stream offset hi:lo (after a lost or corrupted frame)
 *
 * The next frame is loaded when a read finishes, so a frame holds what was waiting at the end of
 * the previous read: data written in between arrives on the read after next. Frames are sent
 * once; the Pi checks offsets and CRCs and asks for a resend when one goes missing.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace pilink {

constexpr uint8_t FRAME_LEN = 32;    // the whole transmit FIFO: nothing to refill mid-read
constexpr uint8_t FRAME_HEAD = 6;
constexpr uint8_t FRAME_DATA = FRAME_LEN - FRAME_HEAD - 2;   // 24
constexpr uint8_t MAGIC = 0xA5;
constexpr uint8_t MSG_COMMAND = 0x01;
constexpr uint8_t MSG_REWIND = 0x02;
constexpr uint8_t CMD_MAX = 28;      // a command plus its 3 framing bytes fits the 32-byte FIFO

struct Stats {
    uint32_t reads;       // frames the Pi has read
    uint32_t commands;    // commands received
    uint32_t badWrites;   // writes dropped: bad CRC or malformed
    uint32_t rewinds;     // resend requests
    uint32_t lostBytes;   // output dropped because the Pi fell more than the buffer behind
};

// Start the slave. Safe with nothing connected: the pins idle high on their pull-ups.
bool begin(int sdaPin, int sclPin, uint8_t address);

// Queue output for the Pi. Dropped unless the Pi has read in the last couple of seconds, so a
// Pi that isn't listening doesn't come back to a buffer full of old samples.
void write(const char* data, size_t len);

// The Pi is reading (a frame in the last 2 s).
bool active();

// The next command the Pi sent, NUL-terminated; 0 when there is none.
size_t takeCommand(char* buf, size_t cap);

Stats stats();

}  // namespace pilink
