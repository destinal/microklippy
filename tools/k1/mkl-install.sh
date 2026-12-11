#!/bin/sh
# microklippy in place of Creality's Klippy on a K1-family printer (1.3.x firmware).
# Runs on the printer, from the folder it lives in (/usr/data/microklippy):
#
#   mkl-install.sh on       start microklippy in Klippy's place from now on (restarts Klipper)
#   mkl-install.sh off      back to Creality's Klippy (restarts Klipper)
#   mkl-install.sh status   which one the start script runs
#   mkl-install.sh remove   the start script as it was, and back to Creality's Klippy
#
# Creality's Klippy tree (/usr/share/klipper) is not touched. The start script
# /etc/init.d/S55klipper_service gets one line, which runs microklippy with the same
# arguments (printer.cfg, -l log, -a /tmp/klippy_uds) while the file "enabled" is here.
# The original script is kept here as S55klipper_service.orig.
set -e
HERE=/usr/data/microklippy
INIT=/etc/init.d/S55klipper_service
MARK="# microklippy"
LINE="[ -f $HERE/enabled ] && [ -x $HERE/microklippy ] && { PROG=$HERE/microklippy; PY_SCRIPT=; } $MARK"

patch_init() {
    grep -q "$MARK" "$INIT" && return 0
    [ -f "$HERE/S55klipper_service.orig" ] || cp -p "$INIT" "$HERE/S55klipper_service.orig"
    # after the line that names Klippy's script
    sed -i "/^PY_SCRIPT=/a $LINE" "$INIT"
    grep -q "$MARK" "$INIT" || { echo "could not change $INIT" >&2; exit 1; }
}

case "$1" in
on)
    patch_init
    touch "$HERE/enabled"
    sync
    "$INIT" restart
    echo "microklippy runs in Klippy's place"
    ;;
off)
    rm -f "$HERE/enabled"
    sync
    "$INIT" restart
    echo "Creality's Klippy runs"
    ;;
remove)
    rm -f "$HERE/enabled"
    if [ -f "$HERE/S55klipper_service.orig" ]; then
        cp -p "$HERE/S55klipper_service.orig" "$INIT"
    fi
    sync
    "$INIT" restart
    echo "start script restored; Creality's Klippy runs"
    ;;
status)
    if grep -q "$MARK" "$INIT" && [ -f "$HERE/enabled" ]; then
        echo "microklippy"
    else
        echo "Creality's Klippy"
    fi
    ;;
*)
    echo "usage: $0 on|off|status|remove" >&2
    exit 2
    ;;
esac
