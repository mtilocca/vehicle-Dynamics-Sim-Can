#!/usr/bin/env bash
# scripts/gen_http_token.sh  (kept for old instructions)
# The web server and UART shell no longer use a token, so nothing is generated
# for them. This only (re)generates the TLS certificate and key that the MQTTS
# client still needs, by delegating to gen_tls_certs.sh.
#
# Usage:
#   bash scripts/gen_http_token.sh      # same as: bash scripts/gen_tls_certs.sh
set -euo pipefail
bash "$(dirname "$0")/gen_tls_certs.sh"
