// HTTP server (port 80): page, /api routes, OTA, captive portal.
// Bus writes only through POST /api/output when write_on is active (SPEC 11).
#pragma once
#include <stdint.h>

void web_begin();
void web_loop();                 // call often from loop()
void web_ap_started();           // start the captive DNS once the AP is up
uint32_t web_last_request_ms();  // millis() of the last HTTP request, 0 = none yet
bool web_ota_running();
uint8_t web_stream_clients();    // open /api/stream connections (SPEC 12)
