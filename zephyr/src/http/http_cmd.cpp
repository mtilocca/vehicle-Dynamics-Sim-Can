// zephyr/src/http/http_cmd.cpp
// HTTP request parsing and actuator command injection.
//
// There is no authentication: the web server is meant for a trusted LAN only.
// Input values are clamped to physical limits before writing to g_cmd.

#include <zephyr/kernel.h>
#include <zephyr/net/socket.h>
#include <zephyr/logging/log.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>  /* strncasecmp */

#include "sim/actuator_cmd.hpp"
#include "mqtt/mqtt_client.hpp"

LOG_MODULE_DECLARE(hdv_sim, LOG_LEVEL_INF);

extern sim::ActuatorCmd g_cmd;
extern struct k_mutex   g_cmd_mutex;
extern atomic_t         g_ctrl_source;

// ── Helpers ───────────────────────────────────────────────────────────────────

static inline double clamp_d(double v, double lo, double hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static const char* find_param(const char* qs, const char* key)
{
    int klen = (int)strlen(key);
    const char* p = qs;
    while (*p) {
        if (strncmp(p, key, klen) == 0 && p[klen] == '=')
            return p + klen + 1;
        while (*p && *p != '&') ++p;
        if (*p == '&') ++p;
    }
    return nullptr;
}

// ── Request line reader ───────────────────────────────────────────────────────
// Reads the first HTTP line and fills method, path, and query separately.
// Example line: "GET /dash?steer=5&torque=0 HTTP/1.1\r\n"
void read_request_line(int fd,
                       char* method_out, int mlen,
                       char* path_out,   int plen,
                       char* query_out,  int qlen)
{
    method_out[0] = path_out[0] = query_out[0] = '\0';

    char line[256];
    int  li = 0;
    while (li < (int)sizeof(line) - 1) {
        char c;
        if (zsock_recv(fd, &c, 1, 0) <= 0) break;
        if (c == '\n') break;
        line[li++] = c;
    }
    // Strip trailing \r
    if (li > 0 && line[li-1] == '\r') li--;
    line[li] = '\0';

    // Parse "METHOD /path?query HTTP/x.x"
    char* p = line;

    // Method
    int i = 0;
    while (*p && *p != ' ' && i < mlen - 1) method_out[i++] = *p++;
    method_out[i] = '\0';
    while (*p == ' ') ++p;

    // Path
    i = 0;
    while (*p && *p != '?' && *p != ' ' && i < plen - 1) path_out[i++] = *p++;
    path_out[i] = '\0';

    // Query (after '?', before ' ')
    if (*p == '?') {
        ++p;
        i = 0;
        while (*p && *p != ' ' && i < qlen - 1) query_out[i++] = *p++;
        query_out[i] = '\0';
    }
}

// ── Header reader ─────────────────────────────────────────────────────────────
// Drains all headers and captures Content-Length (0 if absent).
void read_headers(int fd, int* content_len)
{
    *content_len = 0;

    char line[256];
    int  li = 0;

    while (true) {
        char c;
        if (zsock_recv(fd, &c, 1, 0) <= 0) break;

        if (c == '\n') {
            if (li > 0 && line[li-1] == '\r') li--;
            line[li] = '\0';

            if (li == 0) break;  // blank line = end of headers

            if (strncasecmp(line, "Content-Length:", 15) == 0) {
                *content_len = (int)atoi(line + 15);
            }

            li = 0;
        } else if (li < (int)sizeof(line) - 1) {
            line[li++] = c;
        }
    }
}

// ── Command application ───────────────────────────────────────────────────────
void apply_web_cmd(const char* qs)
{
    sim::ActuatorCmd cmd;
    k_mutex_lock(&g_cmd_mutex, K_FOREVER);
    cmd = g_cmd;
    k_mutex_unlock(&g_cmd_mutex);

    const char* v;
    if ((v = find_param(qs, "steer")))
        cmd.steer_cmd_deg       = clamp_d(atof(v), -45.0, 45.0);
    if ((v = find_param(qs, "torque")))
        cmd.drive_torque_cmd_nm = clamp_d(atof(v), 0.0, 145000.0);
    if ((v = find_param(qs, "brake")))
        cmd.brake_cmd_pct       = clamp_d(atof(v), 0.0, 100.0);
    if ((v = find_param(qs, "gear"))) {
        cmd.gear_position = (v[0] == 'F') ? sim::GearPosition::FORWARD :
                            (v[0] == 'R') ? sim::GearPosition::REVERSE :
                                            sim::GearPosition::NEUTRAL;
    }
    if ((v = find_param(qs, "enable"))) cmd.system_enable = (v[0] == '1');

    // Control source switch — changes which thread is allowed to write g_cmd.
    if ((v = find_param(qs, "ctrl"))) {
        if      (strncmp(v, "mqtt", 4) == 0) atomic_set(&g_ctrl_source, CTRL_MQTT);
        else if (strncmp(v, "http", 4) == 0) atomic_set(&g_ctrl_source, CTRL_HTTP);
        else                                  atomic_set(&g_ctrl_source, CTRL_CAN);
    }

    // MQTT broker address / port — triggers a reconnect if changed.
    if ((v = find_param(qs, "broker_addr"))) {
        // Decode %2E → '.' (browsers may percent-encode dots in form values)
        char decoded[32]{};
        int di = 0;
        for (int si = 0; v[si] && v[si] != '&' && di < (int)sizeof(decoded) - 1; ++si) {
            if (v[si] == '%' && v[si+1] && v[si+2]) {
                char hex[3] = { v[si+1], v[si+2], '\0' };
                decoded[di++] = (char)strtol(hex, nullptr, 16);
                si += 2;
            } else {
                decoded[di++] = v[si];
            }
        }
        decoded[di] = '\0';
        if (di > 0) {
            strncpy(g_mqtt_broker_addr, decoded, sizeof(g_mqtt_broker_addr) - 1);
            g_mqtt_broker_addr[sizeof(g_mqtt_broker_addr) - 1] = '\0';
            g_mqtt_reconnect_req = true;
        }
    }
    if ((v = find_param(qs, "broker_port"))) {
        int p = atoi(v);
        if (p > 0 && p < 65536) {
            g_mqtt_broker_port = p;
            g_mqtt_reconnect_req = true;
        }
    }

    // Only write g_cmd when HTTP is the active control source.
    if (atomic_get(&g_ctrl_source) != CTRL_HTTP) {
        return;
    }

    cmd.last_update_t_s = (double)k_uptime_get_32() / 1000.0;

    k_mutex_lock(&g_cmd_mutex, K_FOREVER);
    g_cmd = cmd;
    k_mutex_unlock(&g_cmd_mutex);
}
