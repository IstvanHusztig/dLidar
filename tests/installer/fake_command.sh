#!/bin/bash
# Stands in for the system commands install.sh calls (linked under each name).
# FAKE is a folder with the pretended state; every call goes to $FAKE/calls.
# With KILL_AT = n the n-th call kills the installer's process group, like a
# power cut there.
me=${0##*/}
echo "$me $*" >> "$FAKE/calls"
if [ -n "$KILL_AT" ] && [ "$(wc -l < "$FAKE/calls")" -ge "$KILL_AT" ]; then
    kill -9 0
fi
state() { cat "$FAKE/$1" 2>/dev/null; }
case "$me $*" in
"id -u") state uid ;;
"id -gn "*) echo scan ;;
"getent passwd "*) echo "$2:x:1000:1000::/home/$2:/bin/bash" ;;
"dpkg --print-architecture") state arch ;;
"nmcli -t -f DEVICE,TYPE device") state devices ;;
"nmcli -g connection.uuid connection show lidar") [ -f "$FAKE/lidar" ] && echo uuid || exit 10 ;;
"nmcli connection add "*)
    shift 8 # connection add type ethernet con-name lidar ifname eth0
    printf '%s\n' "$@" > "$FAKE/lidar" ;;
"nmcli connection modify lidar "*) shift 3; printf '%s\n' "$@" > "$FAKE/lidar" ;;
"systemctl is-active --quiet "*) grep -qx "$3" "$FAKE/active" ;;
"systemctl restart avahi-daemon") echo avahi-daemon >> "$FAKE/active" ;;
"systemctl restart dlidar") [ -f "$FAKE/dlidar_fails" ] || echo dlidar >> "$FAKE/active" ;;
"systemctl enable "*) echo "$3" >> "$FAKE/enabled" ;;
"ldd "*) state ldd ;;
"ip -o addr show dev eth0") echo "2: eth0    inet 192.168.7.20/24 brd 192.168.7.255 scope global eth0" ;;
"ip -o -4 addr show dev eth0") state eth_address ;;
"ip -o -4 addr show") state addresses ;;
"ip -o route show default") state routes ;;
"ss "*) state ss ;;
"ssh "*) state ssh >&2; exit 255 ;;
"apt-get "*) [ ! -f "$FAKE/offline" ] ;;
"journalctl -u dlidar "*) state journal ;;
esac
