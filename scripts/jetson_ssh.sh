#!/bin/bash

set_jetson_target() {
    case "$1" in
        *@*)
            JETSON_USER="${1%%@*}"
            JETSON_HOST="${1#*@}"
            ;;
        *)
            JETSON_HOST="$1"
            ;;
    esac
}

resolve_jetson_ssh() {
    if [ -z "${JETSON_KEY:-}" ] && [ -f "$HOME/.ssh/${JETSON_HOST%%.*}" ]; then
        JETSON_KEY="$HOME/.ssh/${JETSON_HOST%%.*}"
    fi
    SSH_OPTS=()
    if [ -n "${JETSON_KEY:-}" ]; then
        SSH_OPTS=(-i "$JETSON_KEY" -o IdentitiesOnly=yes)
        echo "Using key ${JETSON_KEY}"
    fi
    if [ -z "${JETSON_USER:-}" ]; then
        local candidates candidate
        candidates=("$(ssh -G "$JETSON_HOST" 2>/dev/null | awk '$1 == "user" { print $2; exit }')" ben user)
        JETSON_USER="${candidates[0]}"
        if [ -n "${JETSON_KEY:-}" ]; then
            for candidate in "${candidates[@]}"; do
                if ssh "${SSH_OPTS[@]}" -o BatchMode=yes -o ConnectTimeout=5 \
                    "${candidate}@${JETSON_HOST}" true 2>/dev/null; then
                    JETSON_USER="$candidate"
                    break
                fi
            done
        fi
    fi
}
