/*
 * test_modem_scan - find the A7670E's UART.
 *
 * Drives the EN line (both polarities, since board silkscreens disagree about
 * whether EN is active high or low), waits out the module's boot, then throws
 * "AT" at both pin orders. Run after any wiring change.
 *
 * Baud is fixed at 115200/9600: the earlier full sweep proved baud is not the
 * variable, so spending 40 s re-testing it just delays the answer.
 */

#include <Arduino.h>

#define EN_PIN   8
#define RX_A     18
#define TX_A     17

static const int  PINS[][2] = { {RX_A, TX_A}, {TX_A, RX_A} };   // {esp32_rx, esp32_tx}
static const long BAUDS[]   = { 115200, 9600 };

// One AT exchange. Returns whatever came back, empty on silence.
static String probe(int rx, int tx, long baud)
{
    String reply;
    Serial1.begin(baud, SERIAL_8N1, rx, tx);
    delay(120);
    while (Serial1.available()) Serial1.read();     // flush boot noise

    for (int attempt = 0; attempt < 3; attempt++) {
        Serial1.print("AT\r\n");
        const uint32_t deadline = millis() + 400;
        while (millis() < deadline) {
            while (Serial1.available()) {
                const char c = (char)Serial1.read();
                if (isPrintable(c) || c == '\r' || c == '\n') reply += c;
            }
            if (reply.length() > 60) break;
        }
        if (reply.length() > 0) break;
    }

    Serial1.end();
    reply.trim();
    return reply;
}

// Assert EN at the given level, wait for the module to boot, then scan.
// The A7670E takes ~10-15 s from power-on to AT-ready, so we keep retrying
// rather than probing once and calling it dead.
static bool pass(int enLevel)
{
    Serial.printf("\n--- EN (GPIO%d) driven %s ---\n", EN_PIN, enLevel ? "HIGH" : "LOW");
    pinMode(EN_PIN, OUTPUT);
    digitalWrite(EN_PIN, enLevel);

    const uint32_t deadline = millis() + 30000;
    int round = 0;
    while (millis() < deadline) {
        round++;
        for (size_t p = 0; p < sizeof(PINS) / sizeof(PINS[0]); p++) {
            for (size_t b = 0; b < sizeof(BAUDS) / sizeof(BAUDS[0]); b++) {
                const String r = probe(PINS[p][0], PINS[p][1], BAUDS[b]);
                if (r.length()) {
                    Serial.printf("\n  *** ANSWER *** rx=%d tx=%d @ %ld : %s\n",
                                  PINS[p][0], PINS[p][1], BAUDS[b], r.c_str());
                    return true;
                }
            }
        }
        Serial.printf("  round %d: silence (%lu s elapsed)\n",
                      round, (unsigned long)((millis() - (deadline - 30000)) / 1000));
    }
    return false;
}

void setup()
{
    Serial.begin(115200);
    delay(2500);                 // USB CDC needs a moment before the host attaches
    Serial.println("\n\n=== A7670E scan with EN control ===");

    if (pass(HIGH) || pass(LOW)) {
        Serial.println("\nModem found - note the pin order and baud above.");
        return;
    }

    Serial.println("\nSilent on both EN polarities, both pin orders.");
    Serial.println("The UART is not the problem. Check VBAT at the module:");
    Serial.println("  A7670E needs 3.4-4.2 V (3.8 V nominal), ~2 A peak.");
    Serial.println("  3.3 V is BELOW its minimum - it will not start.");
}

void loop() {}
