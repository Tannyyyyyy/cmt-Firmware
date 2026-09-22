/*
 * test_4g_mqtt - SIMCom A7670E (4G LTE Cat-1) -> MQTT publisher.
 *
 * Brings the modem up, walks the AT setup explicitly so every stage is visible
 * on the console, attaches a PDP context, then publishes JSON to an MQTT broker
 * on a fixed interval and reconnects on its own when anything drops.
 *
 * =========================================================================
 * WIRING
 * =========================================================================
 *
 *   ESP32-S3            A7670E
 *   --------            ------
 *   GPIO18  (RX) <----- TXD        modem talks, ESP32 listens
 *   GPIO17  (TX) -----> RXD        ESP32 talks, modem listens
 *   GPIO8        -----> EN/PWRKEY  power-on control (see MODEM_EN_ACTIVE)
 *   GND          <----> GND        MUST be common, or the UART floats
 *
 * TX goes to RX and RX goes to TX. They cross. If the module is silent, the
 * most common cause after power is that these two are wired straight through.
 *
 * ---- POWER: read this before blaming the wiring ----
 *
 * The A7670E runs from 3.4-4.2 V (3.8 V nominal) and pulls ~2 A in short bursts
 * while it attaches to the network. It CANNOT run from the ESP32's 3.3 V pin:
 * 3.3 V is below its minimum, and that regulator cannot source the peaks even
 * if the voltage were in range.
 *
 *   - Give VBAT its own 3.4-4.2 V supply (a buck from 5 V, or a Li-ion cell).
 *   - Put >= 1000 uF (2200 uF is safer) of bulk electrolytic AT the module's
 *     VBAT/GND pins. Without it the rail collapses during transmit bursts even
 *     from an otherwise adequate supply.
 *   - A module that never answers AT is almost always under-powered, not
 *     mis-wired. Measure VBAT at the module pins with the board running.
 *
 * Note also that a bare A7670E module's UART is 1.8 V logic. Most breakout
 * boards level-shift it to 3.3 V; a raw module does not. If yours is bare you
 * need a level shifter between it and the ESP32.
 *
 * =========================================================================
 * LIBRARIES  (Arduino IDE -> Library Manager)
 * =========================================================================
 *   TinyGSM       by Volodymyr Shymanskyy
 *   PubSubClient  by Nick OLeary
 *   ArduinoJson   by Benoit Blanchon
 *
 * Board: ESP32S3 Dev Module, USB CDC On Boot: Enabled.
 */

#define TINY_GSM_MODEM_SIM7600     // A7670E speaks the SIM7600 AT command set
#define TINY_GSM_RX_BUFFER 1024

#include <TinyGsmClient.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <esp_mac.h>

// ---------------------------------------------------------------------------
// WIRING / HARDWARE
// ---------------------------------------------------------------------------
#define MODEM_RX        18         // ESP32 receives  <- A7670E TXD
#define MODEM_TX        17         // ESP32 transmits -> A7670E RXD
#define MODEM_EN         8         // EN / PWRKEY, -1 if the module self-starts
#define MODEM_EN_ACTIVE  HIGH      // level that turns the module ON
#define MODEM_BAUD  115200         // A7670E factory default

// ---------------------------------------------------------------------------
// SIM / CARRIER  -  GOMO (Singtel MVNO, Singapore)
// ---------------------------------------------------------------------------
#define APN       "internet"       // GOMO APN
#define SIM_USER  ""               // GOMO needs no PDP username
#define SIM_PASS  ""
#define SIM_PIN   ""               // "" if the SIM has no PIN

// ---------------------------------------------------------------------------
// MQTT BROKER
// ---------------------------------------------------------------------------
// On cellular the board sits behind carrier-grade NAT, so the broker must be
// reachable from the public internet. A 192.168.x.x address will never connect.
#define BROKER      "162.141.142.185"
#define BROKER_PORT 1884
#define MQTT_USER   ""             // "" = anonymous
#define MQTT_PASS   ""
#define BASE_TOPIC  "vehicle"

#define PUBLISH_INTERVAL_MS  5000  // how often to send a payload
#define MQTT_KEEPALIVE_S     60    // keep below the carrier NAT idle timeout

// ---------------------------------------------------------------------------
// Globals
// ---------------------------------------------------------------------------
#define SerialAT Serial1

TinyGsm       modem(SerialAT);
TinyGsmClient gsmClient(modem);
PubSubClient  mqtt(gsmClient);

char devId[24];
char topicData[64];
char topicStatus[64];

uint32_t lastPublishMs = 0;
uint32_t nextMqttTryMs = 0;
uint16_t mqttBackoffMs = 1000;     // doubles to a 30 s ceiling on repeated failure
uint32_t seq           = 0;
uint32_t publishOk     = 0;
uint32_t publishFail   = 0;

static const uint16_t BACKOFF_MIN_MS = 1000;
static const uint16_t BACKOFF_MAX_MS = 30000;

// ---------------------------------------------------------------------------
// AT helpers
// ---------------------------------------------------------------------------

/*
 * Send one AT command and echo everything the modem says back, up to OK/ERROR.
 *
 * TinyGSM has typed helpers for most of this, but they swallow the raw reply.
 * During bring-up the raw text is the whole point: "+CPIN: SIM PIN" and
 * "+CPIN: NOT INSERTED" are very different problems and a bool cannot tell them
 * apart. Used only in setup(), never while TinyGSM is driving the link.
 */
static bool atCommand(const char *cmd, uint32_t timeoutMs = 5000)
{
    while (SerialAT.available()) SerialAT.read();      // drop stale URCs

    Serial.printf("  >> %s\n", cmd);
    SerialAT.print(cmd);
    SerialAT.print("\r\n");

    String reply;
    const uint32_t deadline = millis() + timeoutMs;
    while (millis() < deadline) {
        while (SerialAT.available()) reply += (char)SerialAT.read();
        if (reply.indexOf("OK") >= 0 || reply.indexOf("ERROR") >= 0) break;
        delay(10);
    }

    reply.trim();
    if (reply.length() == 0) {
        Serial.println("  << (no response)");
        return false;
    }

    // Reprint multi-line replies with a consistent indent.
    reply.replace("\r\n", "\n");
    while (reply.indexOf("\n\n") >= 0) reply.replace("\n\n", "\n");
    Serial.print("  << ");
    for (unsigned int i = 0; i < reply.length(); i++) {
        Serial.print(reply[i]);
        if (reply[i] == '\n') Serial.print("     ");
    }
    Serial.println();

    return reply.indexOf("ERROR") < 0;
}

// Hold EN at its active level long enough for the module PMU to latch on.
static void modemPowerOn()
{
#if MODEM_EN >= 0
    Serial.printf("[modem] asserting EN on GPIO%d\n", MODEM_EN);
    pinMode(MODEM_EN, OUTPUT);
    digitalWrite(MODEM_EN, MODEM_EN_ACTIVE);
    delay(1200);                        // A7670E wants a ~500 ms - 1 s assertion

    // Left asserted: on most carrier boards EN is a level, not a pulse. If your
    // board needs a pulse instead, uncomment these two lines.
    // digitalWrite(MODEM_EN, !MODEM_EN_ACTIVE);
    // delay(200);

    Serial.println("[modem] waiting out boot (~12 s)");
    delay(12000);                       // not AT-ready before this
#endif
}

/*
 * Walk the SIM and radio state explicitly. Every step prints, so a failure
 * names itself here instead of surfacing later as a generic "no network".
 */
static bool modemSetup()
{
    Serial.println("\n[1] modem responsive?");
    bool alive = false;
    for (int i = 0; i < 10 && !alive; i++) alive = atCommand("AT", 1000);
    if (!alive) {
        Serial.println("    FAIL - no AT response.");
        Serial.println("    Check VBAT at the module (3.4-4.2 V), then TX/RX crossing.");
        return false;
    }

    atCommand("ATE0");                  // echo off, keeps the log readable
    atCommand("ATI");                   // model / firmware revision
    atCommand("AT+CMEE=2");             // verbose errors rather than bare "ERROR"

    Serial.println("\n[2] SIM status");
    if (strlen(SIM_PIN) > 0) {
        char buf[32];
        snprintf(buf, sizeof(buf), "AT+CPIN=%s", SIM_PIN);
        atCommand(buf);
        delay(2000);
    }
    if (!atCommand("AT+CPIN?")) {
        Serial.println("    FAIL - SIM not ready: not inserted, locked, or dead.");
        return false;
    }
    atCommand("AT+CICCID");             // ICCID, confirms the card is readable

    Serial.println("\n[3] signal quality");
    // +CSQ: <rssi>,<ber>   rssi 99 = no signal; 10-31 usable, higher is better.
    atCommand("AT+CSQ");

    Serial.println("\n[4] APN / PDP context");
    // Context 1 is the one the A7670 attaches by default.
    char cgdcont[96];
    snprintf(cgdcont, sizeof(cgdcont), "AT+CGDCONT=1,\"IP\",\"%s\"", APN);
    atCommand(cgdcont);

    Serial.println("\n[5] LTE registration");
    atCommand("AT+CGREG?");             // GPRS/EDGE registration
    atCommand("AT+CEREG?");             // LTE (EPS) registration - the one that matters
    atCommand("AT+COPS?");              // which operator we landed on
    atCommand("AT+CGATT?");             // 1 = attached to the packet domain

    return true;
}

// ---------------------------------------------------------------------------
// Network
// ---------------------------------------------------------------------------

static bool networkConnect()
{
    Serial.print("\n[6] waiting for network registration... ");
    if (!modem.waitForNetwork(120000L)) {
        Serial.println("FAILED");
        Serial.println("    Antenna connected? SIM active? LTE Cat-1 coverage here?");
        return false;
    }
    Serial.printf("ok\n    operator : %s\n    signal   : %d (0-31, higher is better)\n",
                  modem.getOperator().c_str(), modem.getSignalQuality());

    Serial.printf("\n[7] activating PDP context on APN '%s'... ", APN);
    if (!modem.gprsConnect(APN, SIM_USER, SIM_PASS)) {
        Serial.println("FAILED");
        Serial.println("    Wrong APN, or the SIM has no data allowance.");
        return false;
    }
    Serial.printf("ok\n    IP address : %s\n", modem.getLocalIP().c_str());
    return true;
}

/*
 * Re-establish the cellular side after a drop. Tried before any MQTT reconnect,
 * because a dead PDP context makes every socket attempt fail in a way that
 * looks like a broker problem.
 */
static bool networkEnsure()
{
    if (modem.isNetworkConnected() && modem.isGprsConnected()) return true;

    Serial.println("\n[net] cellular link lost, re-attaching");
    modem.gprsDisconnect();
    delay(500);

    if (!modem.waitForNetwork(60000L)) {
        Serial.println("[net] still no network");
        return false;
    }
    if (!modem.gprsConnect(APN, SIM_USER, SIM_PASS)) {
        Serial.println("[net] PDP re-activation failed");
        return false;
    }
    Serial.printf("[net] back up, IP %s\n", modem.getLocalIP().c_str());
    return true;
}

// ---------------------------------------------------------------------------
// MQTT
// ---------------------------------------------------------------------------

static bool mqttEnsure()
{
    if (mqtt.connected()) return true;

    const uint32_t now = millis();
    if ((int32_t)(now - nextMqttTryMs) < 0) return false;   // still backing off

    if (!networkEnsure()) {
        nextMqttTryMs = now + 5000;
        return false;
    }

    Serial.printf("[mqtt] connecting to %s:%d as %s... ", BROKER, BROKER_PORT, devId);

    const char *user = strlen(MQTT_USER) ? MQTT_USER : nullptr;
    const char *pass = strlen(MQTT_PASS) ? MQTT_PASS : nullptr;

    // Last will: if the link dies without a clean disconnect the broker
    // publishes "offline" on our behalf, so a subscriber can tell a dead board
    // from one that simply has nothing to say.
    const bool ok = mqtt.connect(devId, user, pass,
                                 topicStatus, 1, true, "{\"state\":\"offline\"}");

    if (!ok) {
        // rc -2 = TCP failed, -4 = timeout, 4 = bad credentials, 5 = not authorised.
        Serial.printf("failed rc=%d, retrying in %u ms\n", mqtt.state(), mqttBackoffMs);
        nextMqttTryMs = now + mqttBackoffMs;
        mqttBackoffMs = (mqttBackoffMs >= BACKOFF_MAX_MS / 2)
                      ? BACKOFF_MAX_MS : (uint16_t)(mqttBackoffMs * 2);
        return false;
    }

    Serial.println("ok");
    mqttBackoffMs = BACKOFF_MIN_MS;

    // Retained birth message, so a subscriber connecting later sees our state.
    char birth[192];
    snprintf(birth, sizeof(birth),
             "{\"state\":\"online\",\"dev\":\"%s\",\"op\":\"%s\",\"csq\":%d}",
             devId, modem.getOperator().c_str(), modem.getSignalQuality());
    mqtt.publish(topicStatus, (const uint8_t *)birth, strlen(birth), true);

    Serial.printf("[mqtt] publishing to %s every %d ms\n", topicData, PUBLISH_INTERVAL_MS);
    return true;
}

/*
 * Build one payload.
 *
 * Everything here is real board/modem telemetry, so the sketch is useful before
 * any sensor exists. Add your own readings where marked - keep the keys short,
 * they go out on every message and you are paying for the bytes.
 */
static size_t buildPayload(char *out, size_t outSize)
{
    JsonDocument doc;

    doc["dev"]  = devId;
    doc["seq"]  = seq;
    doc["up"]   = millis() / 1000;            // uptime in seconds
    doc["csq"]  = modem.getSignalQuality();   // 0-31, 99 = unknown
    doc["heap"] = ESP.getFreeHeap();
    doc["pub"]  = publishOk;
    doc["fail"] = publishFail;

    // ---- your sensor readings go here ----
    // JsonObject s = doc["sensor"].to<JsonObject>();
    // s["temp"] = readTemperature();
    // s["rh"]   = readHumidity();

    return serializeJson(doc, out, outSize);
}

static void publishOnce()
{
    char payload[512];
    const size_t len = buildPayload(payload, sizeof(payload));

    if (len == 0 || len >= sizeof(payload)) {
        // Truncation would emit invalid JSON; drop it rather than send garbage.
        publishFail++;
        Serial.println("[pub] payload too large for the buffer, dropped");
        return;
    }

    if (mqtt.publish(topicData, (const uint8_t *)payload, len, false)) {
        publishOk++;
        seq++;
        Serial.printf("[pub] %s\n", payload);
    } else {
        publishFail++;
        Serial.printf("[pub] FAILED (%u bytes), mqtt state %d\n",
                      (unsigned)len, mqtt.state());
    }
}

// ---------------------------------------------------------------------------
// Arduino entry points
// ---------------------------------------------------------------------------

void setup()
{
    Serial.begin(115200);
    delay(2500);                        // USB CDC needs a moment to enumerate

    Serial.println("\n\n===========================================");
    Serial.println("  A7670E 4G -> MQTT");
    Serial.println("===========================================");

    // Board-unique id from the factory MAC, e.g. "canlog-A420F8".
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    snprintf(devId,       sizeof(devId),       "canlog-%02X%02X%02X", mac[3], mac[4], mac[5]);
    snprintf(topicData,   sizeof(topicData),   "%s/%s/data",   BASE_TOPIC, devId);
    snprintf(topicStatus, sizeof(topicStatus), "%s/%s/status", BASE_TOPIC, devId);

    Serial.printf("device : %s\ndata   : %s\nstatus : %s\n\n",
                  devId, topicData, topicStatus);

    SerialAT.begin(MODEM_BAUD, SERIAL_8N1, MODEM_RX, MODEM_TX);
    modemPowerOn();

    if (!modemSetup()) {
        Serial.println("\nSetup failed - fix the above, then reset.");
        return;
    }
    if (!networkConnect()) {
        Serial.println("\nNo data connection - reset to retry.");
        return;
    }

    mqtt.setServer(BROKER, BROKER_PORT);
    mqtt.setKeepAlive(MQTT_KEEPALIVE_S);
    mqtt.setBufferSize(1024);           // PubSubClient defaults to 256, too small

    Serial.println("\n=== ready ===\n");
}

void loop()
{
    // Reconnects the cellular link first, then the broker, with backoff.
    if (!mqttEnsure()) {
        delay(100);
        return;
    }

    mqtt.loop();                        // services keepalive and inbound packets

    const uint32_t now = millis();
    if (now - lastPublishMs >= PUBLISH_INTERVAL_MS) {
        lastPublishMs = now;
        publishOnce();
    }

    delay(10);                          // let the idle task run
}
