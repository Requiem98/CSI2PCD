#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEFAULT_IDF_EXPORT="/home/amedeo/.espressif/v6.0.3/esp-idf/export.sh"

ensure_idf() {
    if command -v idf.py >/dev/null 2>&1; then
        return 0
    fi
    if [[ -n "${IDF_PATH:-}" && -f "${IDF_PATH}/export.sh" ]]; then
        # shellcheck disable=SC1091
        source "${IDF_PATH}/export.sh" >/dev/null
    elif [[ -f "${DEFAULT_IDF_EXPORT}" ]]; then
        # shellcheck disable=SC1090
        source "${DEFAULT_IDF_EXPORT}" >/dev/null
    else
        echo "Error: idf.py not found and ESP-IDF export.sh not located." >&2
        exit 1
    fi
}

build_rx_sink() {
    echo "==> Building rx_sink (ESP32-C5)..."
    idf.py -C "${SCRIPT_DIR}/rx_sink" -B "${SCRIPT_DIR}/rx_sink/build" build
}

build_sat() {
    local sat_id="$1"
    echo "==> Building sat_node SAT_${sat_id} (ESP32-C5)..."
    idf.py -C "${SCRIPT_DIR}/sat_node" -B "${SCRIPT_DIR}/sat_node/build_sat${sat_id}" \
        -DSAT_ID="${sat_id}" build
}

flash_role() {
    local role="$1"
    local port="${2:-}"
    local port_args=()
    if [[ -n "${port}" ]]; then
        port_args=(-p "${port}")
    fi

    case "${role}" in
        rx_sink)
            build_rx_sink
            idf.py -C "${SCRIPT_DIR}/rx_sink" -B "${SCRIPT_DIR}/rx_sink/build" \
                "${port_args[@]}" -b 921600 flash
            ;;
        sat1|sat2|sat3)
            local sat_id="${role#sat}"
            build_sat "${sat_id}"
            idf.py -C "${SCRIPT_DIR}/sat_node" -B "${SCRIPT_DIR}/sat_node/build_sat${sat_id}" \
                "${port_args[@]}" -b 921600 flash
            ;;
        *)
            echo "Unknown role '${role}'. Expected rx_sink | sat1 | sat2 | sat3" >&2
            exit 1
            ;;
    esac
}

usage() {
    cat <<'EOF'
Usage:
  ./firmware/flash.sh build-all
  ./firmware/flash.sh flash <rx_sink|sat1|sat2|sat3> [SERIAL_PORT]
EOF
}

main() {
    if [[ $# -lt 1 ]]; then
        usage
        exit 1
    fi

    ensure_idf

    case "$1" in
        build-all)
            build_rx_sink
            build_sat 1
            build_sat 2
            build_sat 3
            echo "==> All 4 firmwares built successfully."
            ;;
        flash)
            if [[ $# -lt 2 ]]; then
                usage
                exit 1
            fi
            flash_role "$2" "${3:-}"
            ;;
        *)
            usage
            exit 1
            ;;
    esac
}

main "$@"
