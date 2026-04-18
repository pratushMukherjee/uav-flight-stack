/*
 * telemetry_sketch.ino  (REFERENCE ONLY — not built by CMake / CI)
 *
 * Minimal Arduino sketch showing how the MAVLink v2 STATUSTEXT stream
 * from our flight stack could drive status LEDs on an AVR board.
 *
 * Inputs : serial stream of MAVLink v2 bytes (e.g., from a USB-UART bridge
 *          connected to fcs_sitl).
 * Outputs: pin 13 (built-in LED) blinks on STATUSTEXT; pins 9/10/11 light
 *          green/yellow/red on EMERGENCY/WARNING/INFO messages.
 *
 * Implements only the subset needed to parse STATUSTEXT (msgid 253). All
 * CRC-16/X.25 and FSM logic is mirrored from the C++ parser for reference.
 */

#include <Arduino.h>

#define STX_V2 0xFD
#define INCOMPAT_FLAG_SIGNED 0x01

// CRC-extra byte for MSG_STATUSTEXT from common.xml
#define CRC_EXTRA_STATUSTEXT 83

// Pin assignments
static const int LED_ACT  = 13;
static const int LED_INFO = 9;
static const int LED_WARN = 10;
static const int LED_ERR  = 11;

enum ParseState : uint8_t {
    S_IDLE, S_LEN, S_INCOMPAT, S_COMPAT, S_SEQ, S_SYSID, S_COMPID,
    S_MSGID0, S_MSGID1, S_MSGID2, S_PAYLOAD, S_CRCLO, S_CRCHI, S_SIG
};

static ParseState state = S_IDLE;
static uint8_t len_byte = 0;
static uint8_t incompat = 0;
static uint8_t compat = 0;
static uint8_t seq = 0;
static uint8_t sysid = 0;
static uint8_t compid = 0;
static uint32_t msgid = 0;
static uint8_t payload[64];
static uint8_t pay_idx = 0;
static uint8_t crc_lo = 0;
static uint8_t sig_idx = 0;

static uint16_t crc_accum(uint16_t crc, uint8_t b) {
    uint8_t tmp = b ^ (uint8_t)(crc & 0xFF);
    tmp ^= (uint8_t)(tmp << 4);
    crc = (uint16_t)((crc >> 8)
        ^ ((uint16_t)tmp << 8)
        ^ ((uint16_t)tmp << 3)
        ^ ((uint16_t)tmp >> 4));
    return crc;
}

static uint16_t crc_statustext(uint8_t len, uint8_t incompat, uint8_t compat,
                               uint8_t seq, uint8_t sys_, uint8_t comp_,
                               uint32_t mid, const uint8_t* payload) {
    uint16_t crc = 0xFFFF;
    crc = crc_accum(crc, len);
    crc = crc_accum(crc, incompat);
    crc = crc_accum(crc, compat);
    crc = crc_accum(crc, seq);
    crc = crc_accum(crc, sys_);
    crc = crc_accum(crc, comp_);
    crc = crc_accum(crc, mid & 0xFF);
    crc = crc_accum(crc, (mid >> 8) & 0xFF);
    crc = crc_accum(crc, (mid >> 16) & 0xFF);
    for (uint8_t i = 0; i < len; ++i) crc = crc_accum(crc, payload[i]);
    crc = crc_accum(crc, CRC_EXTRA_STATUSTEXT);
    return crc;
}

static void handle_statustext(uint8_t severity) {
    digitalWrite(LED_ACT, HIGH);
    delay(40);
    digitalWrite(LED_ACT, LOW);
    // Severity: 0=EMERGENCY..6=INFO (MAV_SEVERITY)
    if (severity <= 2)      digitalWrite(LED_ERR,  HIGH);
    else if (severity <= 4) digitalWrite(LED_WARN, HIGH);
    else                    digitalWrite(LED_INFO, HIGH);
}

static void reset_parser() {
    state = S_IDLE;
    pay_idx = 0;
    sig_idx = 0;
}

static void feed(uint8_t b) {
    switch (state) {
        case S_IDLE:
            if (b == STX_V2) state = S_LEN;
            break;
        case S_LEN:       len_byte = b; state = S_INCOMPAT; break;
        case S_INCOMPAT:  incompat = b; state = S_COMPAT;   break;
        case S_COMPAT:    compat = b;   state = S_SEQ;      break;
        case S_SEQ:       seq = b;      state = S_SYSID;    break;
        case S_SYSID:     sysid = b;    state = S_COMPID;   break;
        case S_COMPID:    compid = b;   state = S_MSGID0;   break;
        case S_MSGID0:    msgid = b;    state = S_MSGID1;   break;
        case S_MSGID1:    msgid |= ((uint32_t)b << 8);  state = S_MSGID2; break;
        case S_MSGID2:
            msgid |= ((uint32_t)b << 16);
            pay_idx = 0;
            state = (len_byte == 0) ? S_CRCLO : S_PAYLOAD;
            break;
        case S_PAYLOAD:
            if (pay_idx < sizeof(payload)) payload[pay_idx++] = b;
            else pay_idx++;
            if (pay_idx >= len_byte) state = S_CRCLO;
            break;
        case S_CRCLO: crc_lo = b; state = S_CRCHI; break;
        case S_CRCHI: {
            uint16_t rx = (uint16_t)crc_lo | ((uint16_t)b << 8);
            uint16_t calc = crc_statustext(len_byte, incompat, compat, seq,
                                           sysid, compid, msgid, payload);
            if (rx == calc && msgid == 253 /* STATUSTEXT */ && pay_idx >= 1) {
                handle_statustext(payload[0]);
            }
            reset_parser();
            break;
        }
        case S_SIG:
            if (++sig_idx >= 13) reset_parser();
            break;
    }
}

void setup() {
    pinMode(LED_ACT, OUTPUT);
    pinMode(LED_INFO, OUTPUT);
    pinMode(LED_WARN, OUTPUT);
    pinMode(LED_ERR, OUTPUT);
    Serial.begin(57600);
}

void loop() {
    while (Serial.available() > 0) {
        const int b = Serial.read();
        if (b < 0) break;
        feed((uint8_t)b);
    }
}
