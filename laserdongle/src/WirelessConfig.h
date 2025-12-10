// WirelessConfig.h
#ifndef WIRELESS_CONFIG_H
#define WIRELESS_CONFIG_H

#include <Arduino.h>

const char* WIFI_SSID = "LaserLink";
const char* WIFI_PASS = "DoNotConnect";
const int   WIFI_PORT = 8080;
const IPAddress AP_IP(192, 168, 4, 1);

// Optimization: Buffer sizes
#define WIFI_RX_CHUNK_SIZE 256 

#endif