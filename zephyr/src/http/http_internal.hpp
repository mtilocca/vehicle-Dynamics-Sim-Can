// zephyr/src/http/http_internal.hpp
// Internal declarations shared across the HTTP module.
#pragma once

// ── Request parsing (http_cmd.cpp) ────────────────────────────────────────────
// Reads the first request line; fills method ("GET"/"POST"/…), path ("/dash"),
// and query string ("steer=5&torque=0") separately.
void read_request_line(int fd,
                       char* method_out, int mlen,
                       char* path_out,   int plen,
                       char* query_out,  int qlen);

// Reads all headers; returns Content-Length (0 if not present).
void read_headers(int fd, int* content_len);

void apply_web_cmd(const char* qs);

// ── Page builders (http_page.cpp) ────────────────────────────────────────────
void send_shell(int fd);      // GET /dash, /ota — Vite UI entry (index.html)
void send_app_js(int fd);     // GET /app.js   
void send_app_css(int fd);    // GET /app.css  
void send_204(int fd);        // command applied, no body
void send_api_system(int fd); // GET /api/system — threads, memory map, MQTT broker
void send_api_state(int fd);  // GET /api/state — JSON telemetry for JS polling

// ── OTA firmware update (http_ota.cpp) ───────────────────────────────────────
void handle_ota_upload(int fd, int content_length);
void handle_api_reboot(int fd);  // closes fd and reboots — never returns
