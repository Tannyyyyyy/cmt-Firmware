/*
 * test_4g_mqtt - bench test for the SIMCom A7670E + MQTT to Node-RED.
 *
 * Standalone. No CAN, no sensors, no SD. It brings the modem up, attaches to
 * the carrier, connects to the broker and publishes a counter once a second.
 * Get this passing before touching mqtt_manager.cpp.
 *
 * Library needed (once):  Arduino IDE -> Library Manager -> "TinyGSM" by Volodymyr Shymanskyy
 *
 * POWER: the A7670E pulls ~2 A peaks while attaching. It must have its own
 * 3.4-4.2 V supply with real bulk capacitance - NOT the ESP32's 3.3 V regulator.
 * A modem that never answers AT is almost always a brown-out, not wiring.
 */

#define TINY_GSM_MODEM_SIM7600     // A7670E speaks the SIM7600 AT set
#define TINY_GSM_RX_BUFFER 1024

#include <TinyGsmClient.h>
#include <PubSubClient.h>
#include <esp_mac.h>          // esp_read_mac - config.cpp gets this via WiFi.h, we do not

// --- wiring -----------------------------------------------------------------
#define MODEM_RX      18           // ESP32 RX  <- A7670E TXD
#define MODEM_TX      17           // ESP32 TX  -> A7670E RXD
#define MODEM_PWRKEY  -1           // -1 = not wired / module self-starts
#define MODEM_BAUD    115200

// --- SIM --------------------------------------------------------------------
#define APN       "internet"       // AIS/TrueMove: "internet"   dtac: "www.dtac.co.th"
#define SIM_USER  ""
#define SIM_PASS  ""
#define SIM_PIN   ""               // "" if the SIM has no PIN

// --- broker -----------------------------------------------------------------
// On 4G the ESP32 is behind carrier NAT, so a 192.168.x.x broker is unreachable.
// Point Node-RED's mqtt-in node at this same broker and it works from anywhere.
#define BROKER    "162.141.142.185"
#define PORT      1884
#define MQTT_USER ""
#define MQTT_PASS ""

TinyGsm       modem(Serial2);
TinyGsmClient gsmClient(modem);
PubSubClient  mqtt(gsmClient);

char devId[24];
char topicData[64];
uint32_t seq = 0;
uint32_t lastPub = 0;

// Serial <-> modem bridge, so you can type AT commands by hand when something
// upstream fails. Never returns.
static void atPassthrough()
{
    Serial.println("\n[at] passthrough - type AT commands, 115200, Both NL & CR");
    for (;;) {
        while (Serial.available())  Serial2.write(Serial.read());
        while (Serial2.available()) Serial.write(Serial2.read());
    }
}

void setup()
{
    Serial.begin(115200);
    delay(200);
    Serial.println("\n\n=== A7670E -> MQTT bench test ===");

    // Same derivation as config.cpp, so the id matches the real firmware.
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    snprintf(devId, sizeof(devId), "canlog-%02X%02X%02X", mac[3], mac[4], mac[5]);
    snprintf(topicData, sizeof(topicData), "vehicle/%s/data", devId);
    Serial.printf("device id : %s\ntopic     : %s\n", devId, topicData);

    Serial2.begin(MODEM_BAUD, SERIAL_8N1, MODEM_RX, MODEM_TX);

#if MODEM_PWRKEY >= 0
    pinMode(MODEM_PWRKEY, OUTPUT);
    digitalWrite(MODEM_PWRKEY, LOW);
    delay(100);
    digitalWrite(MODEM_PWRKEY, HIGH);   // A7670E wants a ~500 ms pulse
    delay(1000);
    digitalWrite(MODEM_PWRKEY, LOW);
    delay(5000);                        // module boots for several seconds
#endif

    Serial.print("[modem] restarting... ");
    if (!modem.restart()) {
        Serial.println("NO RESPONSE");
        Serial.println("  check: TX/RX not swapped, common GND, modem power rail");
        atPassthrough();
    }
    Serial.println("ok");
    Serial.printf("[modem] %s\n", modem.getModemInfo().c_str());

    if (strlen(SIM_PIN) && modem.getSimStatus() != 3) modem.simUnlock(SIM_PIN);
    Serial.printf("[sim  ] status %d (3 = ready)\n", modem.getSimStatus());

    Serial.print("[net  ] waiting for registration... ");
    if (!modem.waitForNetwork(120000L)) {
        Serial.println("FAILED");
        Serial.println("  check: antenna connected, SIM active, carrier has LTE Cat-1 here");
        atPassthrough();
    }
    Serial.printf("ok  operator=%s  csq=%d\n",
                  modem.getOperator().c_str(), modem.getSignalQuality());

    Serial.printf("[gprs ] attaching to APN '%s'... ", APN);
    if (!modem.gprsConnect(APN, SIM_USER, SIM_PASS)) {
        Serial.println("FAILED - wrong APN?");
        atPassthrough();
    }
    Serial.printf("ok  ip=%s\n", modem.getLocalIP().c_str());

    mqtt.setServer(BROKER, PORT);
    mqtt.setKeepAlive(60);           // cellular NAT drops idle sockets fast
}

void loop()
{
    if (!mqtt.connected()) {
        Serial.printf("[mqtt ] connecting to %s:%d... ", BROKER, PORT);
        const char *u = strlen(MQTT_USER) ? MQTT_USER : nullptr;
        const char *p = strlen(MQTT_PASS) ? MQTT_PASS : nullptr;
        if (mqtt.connect(devId, u, p)) {
            Serial.println("ok");
        } else {
            Serial.printf("failed rc=%d, retry in 5 s\n", mqtt.state());
            delay(5000);
            return;
        }
    }

    mqtt.loop();

    if (millis() - lastPub >= 1000) {
        lastPub = millis();
        char payload[128];
        snprintf(payload, sizeof(payload),
                 "{\"dev\":\"%s\",\"seq\":%lu,\"up\":%lu,\"csq\":%d}",
                 devId, (unsigned long)seq, millis() / 1000, modem.getSignalQuality());

        if (mqtt.publish(topicData, payload)) {
            Serial.printf("[pub  ] %s\n", payload);
            seq++;
        } else {
            Serial.printf("[pub  ] FAILED, state %d\n", mqtt.state());
        }
    }
}
