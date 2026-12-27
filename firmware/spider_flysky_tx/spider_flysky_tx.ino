/* FlySky to spider bridge. Runs on the separate ESP32 (30-pin DevKit).

   FS-i6X ~~~ FS-iA6B i-BUS SERVO port -> this ESP32 GPIO16 (RX2) ~~~ ESP-NOW ~~~ spider

   Receiver +  -> VIN (5 V)     Receiver - -> GND     Signal -> GPIO16
   Sends only while good i-BUS frames arrive, so an unplugged receiver looks like a
   lost signal and the spider sits. Uses its own packet, not the F450 drone's link.
   Blue LED on = sending. Serial Monitor at 115200 shows the channels.            */

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#define IBUS_RX_PIN  16
#define LED_PIN      2
#define RADIO_CH     1       // same number in spider_walk

struct __attribute__((packed)) SpiderPacket { char id[4]; uint16_t ch[6]; };   // same in spider_walk

SpiderPacket packet = {{'S', 'P', 'D', '1'}, {0}};
const uint8_t everyone[6] = {255, 255, 255, 255, 255, 255};
uint32_t last_frame = 0;
bool seen = false;

void read_ibus(void)
{
  static uint8_t f[32], n = 0;
  while (Serial2.available())
  {
    uint8_t c = Serial2.read();
    if (n == 0 && c != 0x20) continue;
    if (n == 1 && c != 0x40) { n = c == 0x20 ? 1 : 0; continue; }
    f[n++] = c;
    if (n < 32) continue;
    n = 0;
    uint16_t sum = 0xFFFF;
    for (int i = 0; i < 30; i++) sum -= f[i];
    if (sum != (uint16_t)(f[30] | f[31] << 8)) continue;
    for (int i = 0; i < 6; i++) packet.ch[i] = f[2 + 2 * i] | f[3 + 2 * i] << 8;
    last_frame = millis();
    seen = true;
  }
}

void setup()
{
  pinMode(LED_PIN, OUTPUT);
  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, IBUS_RX_PIN, -1);
  WiFi.mode(WIFI_STA);
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_channel(RADIO_CH, WIFI_SECOND_CHAN_NONE);
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, everyone, 6);
  peer.channel = RADIO_CH;
  peer.ifidx = WIFI_IF_STA;
  if (esp_now_init() != ESP_OK || esp_now_add_peer(&peer) != ESP_OK) Serial.println("ESP-NOW failed, press EN");
}

void loop()
{
  static uint32_t sent = 0, told = 0;
  read_ibus();
  uint32_t now = millis();
  bool live = seen && now - last_frame < 100;
  if (live && now - sent >= 20)
  {
    sent = now;
    esp_now_send(everyone, (const uint8_t *)&packet, sizeof(packet));
  }
  digitalWrite(LED_PIN, live);
  if (now - told >= 500)
  {
    told = now;
    if (!live) Serial.println("No i-BUS from the receiver");
    else Serial.printf("CH1-6: %u %u %u %u %u %u\n", packet.ch[0], packet.ch[1], packet.ch[2], packet.ch[3], packet.ch[4], packet.ch[5]);
  }
}
