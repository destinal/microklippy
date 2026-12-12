#!/bin/sh
# microklippy in place of Klipper's Klippy on a Raspberry Pi, or any Linux computer where
# Klipper runs as a systemd service (MainsailOS, KIAUH, the BTT CB1 image ...).
# Keep it in the folder that holds the microklippy program, and run it from there:
#
#   sudo ./mkl-install.sh on       microklippy runs in Klippy's place from now on (restarts Klipper)
#   sudo ./mkl-install.sh off      back to Klipper (restarts Klipper)
#   ./mkl-install.sh status        which one the service runs
#
# The service is "klipper"; MKL_SERVICE=NAME picks another (klipper-1 for a second printer on
# KIAUH). Klipper's own files, its service file and its environment file are not changed: a
# systemd drop-in, /etc/systemd/system/SERVICE.service.d/microklippy.conf, starts microklippy
# with the service's own arguments (printer.cfg, -l log, -a socket). "off" removes the drop-in.
# Klipper stays installed: switching back, and Moonraker's updates of Klipper, work as before.
set -e
SERVICE=${MKL_SERVICE:-klipper}
HERE=$(cd "$(dirname "$0")" && pwd)
PROG=$HERE/microklippy
DROPIN_DIR=/etc/systemd/system/$SERVICE.service.d
DROPIN=$DROPIN_DIR/microklippy.conf

need_root() {
    if [ "$(id -u)" != 0 ]; then
        echo "run it with sudo: sudo $0 $1" >&2
        exit 1
    fi
}

# the service's ExecStart as its unit has it, without our drop-in
klipper_exec() {
    systemctl cat "$SERVICE.service" 2>/dev/null | grep '^ExecStart=.' | grep -v "$PROG" | tail -n 1 |
        sed 's/^ExecStart=//'
}

case "$1" in
on)
    need_root on
    [ -x "$PROG" ] || { echo "no microklippy program here: $PROG (copy it beside this script, chmod +x)" >&2; exit 1; }
    cmd=$(klipper_exec)
    if [ -z "$cmd" ]; then
        echo "no systemd service $SERVICE.service with an ExecStart line (MKL_SERVICE=NAME for another)" >&2
        exit 1
    fi
    case "$cmd" in
    *klippy*|*KLIPPER_ARGS*) ;;
    *)
        echo "$SERVICE.service doesn't start Klippy: ExecStart=$cmd" >&2
        exit 1
        ;;
    esac
    # Python's path is the first word; what follows (klippy.py, printer.cfg, -l, -a, -I ...
    # or $KLIPPER_ARGS) is passed on: microklippy skips klippy.py's path and -I. microklippy
    # reports that Python to Moonraker, whose update manager finds Klipper's virtualenv by it.
    python=${cmd%% *}
    args=${cmd#* }
    mkdir -p "$DROPIN_DIR"
    cat > "$DROPIN" <<EOF
# Written by microklippy's mkl-install.sh: microklippy runs in Klippy's place.
# To go back to Klipper: $HERE/mkl-install.sh off
# (or delete this file, then: systemctl daemon-reload; systemctl restart $SERVICE)
[Service]
ExecStart=
ExecStart=$PROG --python-path $python $args
EOF
    systemctl daemon-reload
    systemctl restart "$SERVICE"
    echo "microklippy runs in Klippy's place"
    ;;
off)
    need_root off
    rm -f "$DROPIN"
    rmdir "$DROPIN_DIR" 2>/dev/null || true
    systemctl daemon-reload
    systemctl restart "$SERVICE"
    echo "Klipper runs"
    ;;
status)
    if systemctl show -p ExecStart "$SERVICE.service" 2>/dev/null | grep -q "path=$PROG "; then
        echo "microklippy"
    elif [ -f "$DROPIN" ]; then
        echo "microklippy (installed, but systemd hasn't reloaded it: sudo systemctl daemon-reload)"
    else
        echo "Klipper"
    fi
    ;;
*)
    echo "usage: $0 on|off|status" >&2
    exit 2
    ;;
esac
