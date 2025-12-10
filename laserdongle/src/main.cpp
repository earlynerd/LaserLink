#include <Arduino.h>
#include "Adafruit_TinyUSB.h"
#include "LMCV4Driver.h"
#include <WiFi.h>
#include "WirelessConfig.h"
#include "RingBuffer.h"

LMCV4Driver emu;
// Buffers
RingBuffer<uint8_t, 2048> _wirelessTxBuffer; // USB -> WiFi
RingBuffer<uint8_t, 1024> _wirelessRxBuffer; // WiFi -> USB

WiFiClient client;

void setupWireless() {
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    
    //Serial.print("Connecting to Laser...");
    // Non-blocking connection check could go here
}

void updateWireless() {
    // 1. Maintenance: Keep Connection Alive
    if (WiFi.status() != WL_CONNECTED) {
        // Reconnect logic (simple polling)
        return; 
    }
    
    if (!client.connected()) {
        //Serial.println("Connecting TCP...");
        if (client.connect(AP_IP, WIFI_PORT)) {
            client.setNoDelay(true); // DISABLE NAGLE (Crucial)
            //Serial.println("Connected to Laser!");
            digitalWrite(LED_BUILTIN, HIGH);
        } else {
            digitalWrite(LED_BUILTIN, LOW);
            return; // Try again next loop
        }
    }

    // 2. TX: Send Buffered USB Data -> WiFi
    if (client.connected() && _wirelessTxBuffer.available()) {
        uint8_t buf[WIFI_RX_CHUNK_SIZE];
        int count = 0;
        
        while(count < WIFI_RX_CHUNK_SIZE && _wirelessTxBuffer.available()) {
            uint8_t b; 
            _wirelessTxBuffer.pop(b);
            buf[count++] = b;
        }

        if (count > 0) {
            // This is blocking if network is congested, effectively
            // creating backpressure on the USB side.
            client.write(buf, count);
        }
    }

    // 3. RX: Read WiFi Data -> USB Buffer
    int len = client.available();
    if (len > 0) {
        uint8_t buf[WIFI_RX_CHUNK_SIZE];
        int toRead = min(len, WIFI_RX_CHUNK_SIZE);
        
        int bytesRead = client.read(buf, toRead);
        for(int i=0; i<bytesRead; i++) {
            _wirelessRxBuffer.push(buf[i]);
        }
    }
}


void setup()
{
    emu.begin(&_wirelessTxBuffer);
    setupWireless();
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, LOW);
}

void loop()
{
    emu.update();
    emu.run();
    updateWireless();
}