// zephyr/src/http/http_server.cpp
// Plain HTTP server thread (port 80) — request routing.
//
// Security model (deliberately simple):
//   - No TLS and no authentication. The board is intended for a trusted,
//     isolated LAN only. Do NOT expose port 80 to an untrusted network.
//   - OTA images are still verified by MCUboot (signature check) before boot.
//   - Input values are clamped to physical limits before writing to g_cmd.
//   - TLS credentials are still loaded because the MQTT client (MQTTS to the
//     broker) uses them; they are no longer used by the web server.
//
// Routes:
//   GET  /, /dash, /ota, /login → web UI shell (same single-page app)
//   GET  /dash?...              → apply command, 204
//   GET  /logout                → redirect /dash (kept so old bookmarks work)
//   GET  /api/state             → JSON telemetry snapshot
//   GET  /api/system            → threads, memory map, MQTT broker config
//   GET  /app.js, /app.css      → embedded Vite UI assets
//   POST /api/firmware          → stream firmware binary to slot1
//   POST /api/reboot            → cold-reboot into MCUboot swap
//   other                       → redirect /dash

#include <zephyr/kernel.h>
#include <zephyr/net/socket.h>
#include <zephyr/net/net_ip.h>
#include <zephyr/logging/log.h>
#include <string.h>
#include <stdio.h>

#include "http_internal.hpp"
#include "tls/tls_creds.hpp"

LOG_MODULE_DECLARE(hdv_sim, LOG_LEVEL_INF);

#define HTTP_PORT 80

// ── Response helpers ──────────────────────────────────────────────────────────

static void send_redirect(int fd, const char* location)
{
    char buf[256];
    int n = snprintf(buf, sizeof(buf),
        "HTTP/1.1 302 Found\r\n"
        "Location: %s\r\n"
        "Connection: close\r\n"
        "Content-Length: 0\r\n"
        "\r\n",
        location);
    zsock_send(fd, buf, n, 0);
}

// ── HTTP server thread ────────────────────────────────────────────────────────
static void http_server_thread(void*, void*, void*)
{
    k_msleep(2000);  // let Ethernet settle

    // Not needed by the web server any more, but the MQTT client relies on the
    // credential store being populated (broker CA certificate).
    if (tls_creds_init() != 0) {
        LOG_WRN("TLS credential load failed — MQTTS will not work");
    }

    int srv = zsock_socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (srv < 0) { LOG_ERR("HTTP: socket() failed: %d", srv); return; }

    int opt = 1;
    zsock_setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in addr{};
    addr.sin_family      = AF_INET;
    addr.sin_port        = htons(HTTP_PORT);
    addr.sin_addr.s_addr = INADDR_ANY;

    if (zsock_bind(srv, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
        LOG_ERR("HTTP: bind() failed"); zsock_close(srv); return;
    }
    if (zsock_listen(srv, 3) < 0) {
        LOG_ERR("HTTP: listen() failed"); zsock_close(srv); return;
    }

    LOG_INF("HTTP server listening on 192.168.1.80:%d (no TLS, no auth)", HTTP_PORT);
    LOG_INF("Open http://192.168.1.80/ in your browser");

    while (true) {
        struct sockaddr_in client_addr{};
        socklen_t client_len = sizeof(client_addr);
        int client = zsock_accept(srv, (struct sockaddr*)&client_addr, &client_len);
        if (client < 0) {
            int err = errno;
            if (err == ENOMEM) {
                LOG_WRN("HTTP: accept() ENOMEM — backing off 300 ms");
                k_msleep(300);
            } else {
                LOG_DBG("HTTP: accept() failed (errno=%d)", err);
            }
            continue;
        }

        // ── Parse request ─────────────────────────────────────────────────────
        char method[8]   = {};
        char path[64]    = {};
        char query[128]  = {};
        int  clen        = 0;

        read_request_line(client,
                          method, sizeof(method),
                          path,   sizeof(path),
                          query,  sizeof(query));
        read_headers(client, &clen);

        if (method[0] == '\0') {
            zsock_close(client);
            continue;
        }

        bool is_get          = (method[0] == 'G');
        bool is_post         = (method[0] == 'P');
        bool is_root         = (path[0] == '\0' || strcmp(path, "/") == 0);
        bool is_login        = (strcmp(path, "/login")        == 0);
        bool is_dash         = (strcmp(path, "/dash")         == 0);
        bool is_logout       = (strcmp(path, "/logout")       == 0);
        bool is_ota          = (strcmp(path, "/ota")          == 0);
        bool is_api_state    = (strcmp(path, "/api/state")    == 0);
        bool is_api_system   = (strcmp(path, "/api/system")   == 0);
        bool is_app_js       = (strcmp(path, "/app.js")       == 0);
        bool is_app_css      = (strcmp(path, "/app.css")      == 0);
        bool is_api_firmware = (strcmp(path, "/api/firmware") == 0);
        bool is_api_reboot   = (strcmp(path, "/api/reboot")   == 0);

        // ── Route ─────────────────────────────────────────────────────────────

        if (is_get && (is_root || is_login || is_logout)) {
            send_redirect(client, "/dash");

        } else if (is_get && is_app_js) {
            send_app_js(client);

        } else if (is_get && is_app_css) {
            send_app_css(client);

        } else if (is_get && is_dash) {
            if (query[0]) { apply_web_cmd(query); send_204(client); }
            else          { send_shell(client); }

        } else if (is_get && is_ota) {
            send_shell(client);

        } else if (is_get && is_api_state) {
            send_api_state(client);

        } else if (is_get && is_api_system) {
            send_api_system(client);

        } else if (is_post && is_api_firmware) {
            handle_ota_upload(client, clen);

        } else if (is_post && is_api_reboot) {
            handle_api_reboot(client);   // never returns

        } else {
            send_redirect(client, "/dash");
        }

        zsock_close(client);
    }
}

// Stack kept at 16 KB: OTA flash writes and JSON builders need headroom.
K_THREAD_DEFINE(http_tid, 16384, http_server_thread, NULL, NULL, NULL, 10, 0, 0);
