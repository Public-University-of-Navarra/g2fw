// log_web: serial log in real time on a web page, with the ESP32 as a WiFi access point
// (contract: fw/README.md, section "log_web").
//
// Every line of the firmware is written through `Log` instead of `Serial`. `Log` sends it to the
// serial port as before (same bytes, the VnV tests do not change) and keeps the last
// LOG_WEB_RING_BYTES for the page. Connect to the WiFi network of the ESP32 and open
// http://192.168.4.1 in a browser.
#pragma once

#include <Print.h>
#include <fw_errors.h>
#include <stddef.h>
#include <stdint.h>

// Serial port + copy for the web page. Use it like Serial: Log.printf(...), Log.println(...).
class LogWeb : public Print {
 public:
  size_t write(uint8_t c) override;
  size_t write(const uint8_t* buf, size_t len) override;
};

extern LogWeb Log;

struct log_web_data_t {
  uint8_t clients;    // stations (phones, laptops) connected to the access point
  uint32_t bytes;     // bytes logged since boot
  uint32_t requests;  // HTTP requests served since boot
};

int log_web_begin();   // starts the access point and the web server task (~0.5 s)
int log_web_update();  // never waits: the web server runs in its own task
int log_web_get(log_web_data_t* out);
