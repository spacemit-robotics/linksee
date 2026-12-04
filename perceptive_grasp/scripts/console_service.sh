#!/bin/bash
# linksee-console-service: browser console start/stop/status wrapper.
# Usage: linksee-console-service {start|stop|status|log} [extra args for linksee-console]
# start: launch linksee-console in the background, write pid, print pairing link.
# stop:  SIGTERM the daemon and wait for exit.
# status: show running state.
# log:   tail the console log.

set -u

PID_FILE="${XDG_RUNTIME_DIR:-/tmp}/linksee-console.pid"
LOG_FILE="${XDG_RUNTIME_DIR:-/tmp}/linksee-console.log"

linksee-console-service() {
    local cmd="${1:-}"
    shift || true
    local extra_args=("$@")
    local attempt

    case "$cmd" in
    start)
        if [[ -f "$PID_FILE" ]] && kill -0 "$(cat "$PID_FILE")" 2>/dev/null; then
            echo "already running, pid $(cat "$PID_FILE")"
            echo "pairing link:"
            grep "操作台 http" "$LOG_FILE" | tail -1
            return 0
        fi
        linksee-console "${extra_args[@]}" >>"$LOG_FILE" 2>&1 &
        echo $! >"$PID_FILE"
        # wait for the pairing link to appear in the log
        for ((attempt = 0; attempt < 50; attempt++)); do
            if grep -q "操作台 http" "$LOG_FILE" 2>/dev/null; then
                echo "started, pid $(cat "$PID_FILE")"
                tail -1 "$LOG_FILE"
                return 0
            fi
            if ! kill -0 "$(cat "$PID_FILE")" 2>/dev/null; then
                echo "failed to start, last log lines:"
                tail -5 "$LOG_FILE"
                rm -f "$PID_FILE"
                return 1
            fi
            sleep 0.2
        done
        echo "started, pid $(cat "$PID_FILE") (link not printed yet, see: linksee-console-service log)"
        ;;
    stop)
        if [[ ! -f "$PID_FILE" ]]; then
            echo "not running"
            return 0
        fi
        local pid
        pid=$(cat "$PID_FILE")
        if kill -0 "$pid" 2>/dev/null; then
            kill "$pid"
            for ((attempt = 0; attempt < 50; attempt++)); do
                kill -0 "$pid" 2>/dev/null || break
                sleep 0.2
            done
            if kill -0 "$pid" 2>/dev/null; then
                kill -9 "$pid"
            fi
            echo "stopped"
        else
            echo "not running"
        fi
        rm -f "$PID_FILE"
        ;;
    status)
        if [[ -f "$PID_FILE" ]] && kill -0 "$(cat "$PID_FILE")" 2>/dev/null; then
            echo "running, pid $(cat "$PID_FILE")"
            return 0
        fi
        echo "not running"
        return 1
        ;;
    log)
        tail -n "${1:--50}" "$LOG_FILE"
        ;;
    *)
        echo "usage: linksee-console-service {start|stop|status|log} [extra args]" >&2
        echo "  start : launch in background, print pairing link" >&2
        echo "  stop  : SIGTERM and wait" >&2
        echo "  status: running or not" >&2
        echo "  log   : tail log (default 50 lines, e.g. log 100)" >&2
        return 2
        ;;
    esac
}

linksee-console-service "$@"
