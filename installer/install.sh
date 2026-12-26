#!/usr/bin/env bash
# Makes a fresh Raspberry Pi OS (64-bit, Pi 5) a dLidar scanner, or updates one.
# Part of the dLidar package (installer/make_package.sh); the guide is "Setting
# up a scanner" in docs/manual.html.
#
#   sudo ./install.sh [--name NAME]   install, update or repair
#   ./install.sh --check              only report what works; changes nothing
#
# --name NAME is the station name the phone sees and the recordings carry (1 to
# 20 characters). Without it the name in the settings stays.
#
# Every step compares first and changes only what differs, so the script can
# always be run again: after an interruption, after a change of
# /etc/dlidar/dlidar.toml, or with another version's package.
set -euo pipefail
umask 022
export LC_ALL=C

HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
# shellcheck source=installer/lib.sh
. "$HERE/lib.sh"

# The tests install into a temporary folder; empty on a scanner.
ROOT=${DLIDAR_TEST_ROOT:-}
OPT=$ROOT/opt/dlidar
SETTINGS=$ROOT/etc/dlidar/dlidar.toml
UNIT=$ROOT/etc/systemd/system/dlidar.service
ANNOUNCEMENT=$ROOT/etc/avahi/services/dlidar.service
CHECK_WAIT=${DLIDAR_TEST_WAIT:-30} # s, for the service to answer and the sensor to appear

say() { echo "$*"; }
step() { echo "== $*"; }
stop() {
    echo "STOPPED: $1" >&2
    shift
    for line in "$@"; do echo "  $line" >&2; done
    exit 1
}

# The defaults of a key left out, as in src/app/device_config.h (the tests compare).
DEFAULT_SENSOR=livox_mid360s
DEFAULT_HOST_IP=192.168.1.50
DEFAULT_NAME=dLidar

setting() { python3 -I "$HERE/settings.py" get "$1" "$2" "$3" "$4"; }

# put FILE MODE: writes stdin to FILE if it differs, in one move. Empty input
# means that the command before it failed.
put() {
    local tmp=$1.new
    mkdir -p "$(dirname "$1")"
    cat > "$tmp"
    if [ ! -s "$tmp" ]; then
        rm "$tmp"
        stop "Nothing to write to ${1#"$ROOT"}."
    elif cmp -s "$tmp" "$1"; then
        rm "$tmp"
    else
        chmod "$2" "$tmp"
        sync "$tmp"
        mv "$tmp" "$1"
        say "written: ${1#"$ROOT"}"
    fi
}

# The Pi's only Ethernet port, in ETH.
find_ethernet() {
    local devices
    devices=$(nmcli -t -f DEVICE,TYPE device | awk -F: '$2 == "ethernet" { print $1 }')
    [ -n "$devices" ] || stop "No Ethernet port found; the sensor needs one."
    [ "$(wc -l <<<"$devices")" = 1 ] ||
        stop "More than one Ethernet port ($(tr '\n' ' ' <<<"$devices")); unplug the extra adapter and run this again."
    ETH=$devices
}

eth_has_cable() { [ "$(cat "$ROOT/sys/class/net/$ETH/carrier" 2>/dev/null)" = 1 ]; }

# read_network FILE: the sensor's network from the settings, in LIDAR_IP, HOST_IP.
read_network() {
    LIDAR_IP=$(setting "$1" livox_mid360s lidar_ip "")
    HOST_IP=$(setting "$1" livox_mid360s host_ip "$DEFAULT_HOST_IP")
}

client() { python3 -I "$HERE/tools/phone_client.py" "$@" 2>/dev/null; }

# json PATH: a value of the phone client's answer on stdin, e.g. "sensor.connected".
json() {
    python3 -I -c '
import json, sys
try:
    v = json.load(sys.stdin)["result"]
    for k in sys.argv[1].split("."):
        v = v[k]
    print("" if v is None else str(v))
except (ValueError, KeyError, TypeError):
    pass' "$1"
}

libraries() { ldd "$HERE/bin/dLidar" 2>&1; }

# --- 1. Checks: nothing is changed here ---------------------------------------

check_package() {
    local bad
    bad=$(cd "$HERE" && sha256sum --check --quiet SHA256SUMS 2>&1) ||
        stop "The package is damaged; copy it to the scanner again." "$bad"
    bad=$(libraries | grep 'version .* not found' || true)
    [ -z "$bad" ] || stop "This package was built for a newer system than this one." "$bad"
}

check_user() {
    [ "$(id -u)" = 0 ] || stop "Run it with sudo: sudo $0"
    USER_NAME=${SUDO_USER:-}
    user_ok "$USER_NAME" || stop "Run it with sudo as the user dLidar should run as (now: ${USER_NAME:-root itself})."
    USER_HOME=$(getent passwd "$USER_NAME" | cut -d: -f6)
    [ "$USER_HOME" = "/home/$USER_NAME" ] ||
        stop "The home folder of $USER_NAME is ${USER_HOME:-missing}; dLidar saves its recordings in /home/$USER_NAME."
}

check_system() {
    local why os version lines runs
    # shellcheck source=/dev/null
    os=$(. "$ROOT/etc/os-release" && echo "${ID:-}")
    # shellcheck source=/dev/null
    version=$(. "$ROOT/etc/os-release" && echo "${VERSION_ID:-}")
    why=$(unsupported_system "$(dpkg --print-architecture)" \
        "$(tr -d '\0' 2>/dev/null < "$ROOT/proc/device-tree/model" || true)" "$os" "$version")
    [ -z "$why" ] || stop "$why"
    systemctl is-active --quiet NetworkManager || stop "NetworkManager does not run; dLidar needs it for the sensor and the Wi-Fi."
    command -v python3 > /dev/null || stop "Python is missing: sudo apt install python3"
    if [ -f "$ROOT/boot/firmware/config.txt" ]; then
        lines=$(blocking_boot_lines < "$ROOT/boot/firmware/config.txt")
        [ -z "$lines" ] || stop "Remove these lines from /boot/firmware/config.txt and restart; they turn off Bluetooth or take the pairing button's pin:" "$lines"
    fi
    if [ -f "$UNIT" ] && ! grep -q '^ExecStart=/opt/dlidar/' "$UNIT"; then
        runs=$(sed -n 's/^WorkingDirectory=//p' "$UNIT")
        stop "A dLidar set up by hand runs here, from ${runs:-an unknown folder}; it is not replaced." \
            "This looks like the development Pi. To make it a scanner anyway, first:" \
            "sudo systemctl disable --now dlidar && sudo rm /etc/systemd/system/dlidar.service"
    fi
}

check_settings() {
    local file=$SETTINGS sensor
    [ -f "$file" ] || file=$HERE/dlidar.toml.default
    sensor=$(setting "$file" device sensor "$DEFAULT_SENSOR") || stop "The settings cannot be read: ${file#"$ROOT"}"
    [ "$sensor" = livox_mid360s ] || stop "The settings choose the sensor $sensor; this script only sets up the Mid-360S (livox_mid360s)."
    read_network "$file"
}

check_connection() {
    local addresses
    addresses=$(ip -o addr show dev "$ETH" | awk '{ sub("/.*", "", $4); print $4 }' | tr '\n' ' ')
    # shellcheck disable=SC2086
    if ss -tnpH state established | ssh_on_address $addresses; then
        stop "You are connected over the Ethernet port, which the sensor needs." "Connect the Pi to the Wi-Fi, log in over it, and run this again."
    fi
    if [ "$(ip -o route show default | default_route_device)" = "$ETH" ]; then
        stop "The Pi's internet access runs over the Ethernet port, which the sensor needs." "Connect the Pi to the Wi-Fi, unplug the network cable, and run this again."
    fi
}

check_idle() {
    local state
    systemctl is-active --quiet dlidar || return 0
    state=$(client --wait 5 status.get | json state || true)
    case "$state" in
    idle | error) ;;
    "") stop "dLidar runs but does not answer; it may be saving a recording after a restart." \
        "Try again in some minutes. To stop it: sudo systemctl stop dlidar" ;;
    *) stop "dLidar is busy with a recording ($state). Run this again when it is saved." ;;
    esac
}

# --- 2. System packages -------------------------------------------------------

install_packages() {
    local missing=() pair lost
    for pair in bluetoothctl:bluez rfkill:rfkill pkill:procps avahi-daemon:avahi-daemon; do
        command -v "${pair%%:*}" > /dev/null || missing+=("${pair#*:}")
    done
    [ -d "$ROOT/etc/polkit-1/rules.d" ] || missing+=(polkitd)
    lost=$(libraries | grep 'not found' || true)
    [[ $lost != *libg*-2.0* ]] || missing+=(libglib2.0-0)
    if [ ${#missing[@]} -gt 0 ]; then
        say "installing: ${missing[*]}"
        { apt-get update -q && DEBIAN_FRONTEND=noninteractive apt-get install -q -y --no-install-recommends "${missing[@]}"; } ||
            stop "These system packages could not be installed: ${missing[*]}" "The scanner needs internet access for this. Run the script again once it has it."
    fi
    lost=$(libraries | grep 'not found' || true)
    [ -z "$lost" ] || stop "Libraries are missing:" "$lost"
}

# --- 3. Files -----------------------------------------------------------------

# link TARGET NAME: makes the link NAME point to TARGET, in one move.
link() {
    [ "$(readlink "$2" 2>/dev/null)" = "$1" ] && return
    rm -f "$2.new"
    ln -s "$1" "$2.new"
    mv -T "$2.new" "$2"
}

# Places the version in its folder; it runs only once `current` points to it.
place_version() {
    local release=$OPT/releases/$VERSION new=$OPT/releases/.new
    [ "$HERE" = "$release" ] && return
    if cmp -s "$HERE/SHA256SUMS" "$release/SHA256SUMS" &&
        (cd "$release" && sha256sum --check --status SHA256SUMS); then
        return
    fi
    rm -rf "$new"
    mkdir -p "$new"
    cp -R "$HERE/." "$new/"
    ln -s /etc/dlidar/dlidar.toml "$new/dlidar.toml" # dLidar reads the file next to its bin/
    chown -R root:root "$new"
    sync
    rm -rf "$release" # only a damaged copy, or an earlier test package of this name
    mv "$new" "$release"
    sync
    say "placed: /opt/dlidar/releases/$VERSION"
}

write_settings() {
    if [ ! -f "$SETTINGS" ]; then
        put "$SETTINGS" 644 < "$HERE/dlidar.toml.default"
    fi
    put "$SETTINGS.default" 644 < "$HERE/dlidar.toml.default"
    if [ -n "$NAME" ]; then
        python3 -I "$HERE/settings.py" with-name "$SETTINGS" "$NAME" | put "$SETTINGS" 644
    fi
}

make_recordings_folder() {
    local folder=$ROOT$USER_HOME/PointCloudDump
    [ -d "$folder" ] || mkdir "$folder"
    chown "$USER_NAME:$(id -gn "$USER_NAME")" "$folder"
}

# from_template FILE: a file of systemd/ with the user and the folder filled in;
# comment lines stay.
from_template() {
    sed -E "/^(#|\/\/)/! { s|^User=USER\$|User=$USER_NAME|; s|\"USER\"|\"$USER_NAME\"|; s|REPO|/opt/dlidar/current|g }" \
        "$HERE/systemd/$1"
}

write_rights() {
    local rule
    for rule in 40-dlidar-network.rules 50-dlidar-poweroff.rules; do
        from_template "$rule" | put "$ROOT/etc/polkit-1/rules.d/$rule" 644
    done
}

keep_journal() {
    # 90: after the system's own files, which may keep the journal in memory only.
    put "$ROOT/etc/systemd/journald.conf.d/90-dlidar.conf" 644 <<'CONF'
# dLidar: the phone reads the log back across restarts (log.get).
[Journal]
Storage=persistent
SystemMaxUse=200M
CONF
    systemctl restart systemd-journald
    journalctl --flush
}

# --- 4. Bluetooth and the sensor's network ------------------------------------

set_up_bluetooth() {
    local conf=$ROOT/etc/bluetooth/main.conf text
    if [ -f "$conf" ] && text=$(le_only < "$conf"); then
        [ -f "$conf.before-dlidar" ] || cp "$conf" "$conf.before-dlidar"
    else
        stop "No ControllerMode in /etc/bluetooth/main.conf; reinstall it: sudo apt install --reinstall bluez"
    fi
    put "$conf" 644 <<<"$text"
    rfkill unblock bluetooth
    systemctl enable --quiet bluetooth
    # Always: after an interrupted run the file may be written but not yet read.
    systemctl restart bluetooth
}

set_up_network() {
    local fields
    fields=(connection.interface-name "$ETH"
        connection.autoconnect yes connection.autoconnect-priority 100
        ipv4.method manual ipv4.addresses "$(network_addresses "$LIDAR_IP" "$HOST_IP")"
        ipv4.routes "$(network_routes "$LIDAR_IP" "$HOST_IP")"
        ipv4.gateway "" ipv4.dns "" ipv4.never-default yes
        # Above the Wi-Fi's 600: in the same range the Wi-Fi keeps its devices.
        ipv4.route-metric 700
        ipv6.method disabled)
    if nmcli -g connection.uuid connection show lidar > /dev/null 2>&1; then
        nmcli connection modify lidar "${fields[@]}"
    else
        nmcli connection add type ethernet con-name lidar ifname "$ETH" "${fields[@]}" > /dev/null
    fi
    # Without a cable it comes up by itself once the sensor is plugged in.
    if eth_has_cable; then
        nmcli -w 20 connection up lidar > /dev/null || say "WARNING: the sensor's network did not come up; see the report."
    fi
    if [ -z "$LIDAR_IP" ] && wifi_in_sensor_range; then
        say "WARNING: the Wi-Fi uses the sensor's address range ($HOST_IP/24), so the sensor may not be reached." \
            "Set [livox_mid360s] lidar_ip in /etc/dlidar/dlidar.toml to the sensor's address and run this again."
    fi
}

wifi_in_sensor_range() {
    local addresses
    addresses=$(ip -o -4 addr show | awk -v eth="$ETH" '$2 != eth && $2 != "lo" { print $4 }')
    # shellcheck disable=SC2086
    same_range "$HOST_IP" $addresses
}

# --- 5. Announcement on the network ---------------------------------------------

# Programs such as dMapper find the scanner by it (docs/recordings-download.md).
# Avahi notices a changed file by itself.
announce() {
    local name
    name=$(setting "$SETTINGS" phone name "$DEFAULT_NAME")
    python3 -I "$HERE/announcement.py" "$name" | put "$ANNOUNCEMENT" 644
    systemctl enable --quiet avahi-daemon
    systemctl is-active --quiet avahi-daemon || systemctl restart avahi-daemon
}

# --- 6. Service ---------------------------------------------------------------

# Makes the placed version the one in use; the one before stays as `previous`.
switch_version() {
    local before
    before=$(readlink "$OPT/current" 2>/dev/null || true)
    if [ -n "$before" ] && [ "$before" != "releases/$VERSION" ]; then
        link "$before" "$OPT/previous"
    fi
    link "releases/$VERSION" "$OPT/current"
}

start_service() {
    from_template dlidar.service | put "$UNIT" 644
    systemctl daemon-reload
    systemctl enable --quiet dlidar
    systemctl restart dlidar
}

# Keeps the current and the previous version.
remove_old_versions() {
    local dir keep
    keep=" $(readlink "$OPT/current") $(readlink "$OPT/previous" 2>/dev/null || true) "
    for dir in "$OPT"/releases/* "$OPT/releases/.new"; do
        [ -d "$dir" ] || continue
        [[ $keep == *" releases/${dir##*/} "* ]] || rm -rf "$dir"
    done
}

# --- 7. Report ----------------------------------------------------------------

FAILED=no
ok() { echo "  ok       $1"; }
notice() { echo "  notice   $1"; shift; for line in "$@"; do echo "           $line"; done; }
bad() { FAILED=yes; echo "  FAILED   $1"; shift; for line in "$@"; do echo "           $line"; done; }

report_service() {
    local info version
    info=$(client --wait "$CHECK_WAIT" info.get || true)
    version=$(json version <<<"$info")
    if [ -n "$version" ]; then
        ok "service and phone link: dLidar $version, $(json hostname <<<"$info")"
    elif systemctl is-active --quiet dlidar; then
        bad "phone link: dLidar runs but does not answer" \
            "It may still be saving a recording after a restart. Its log: journalctl -u dlidar -e"
    else
        bad "service: dLidar does not run. Its last lines:" "$(journalctl -u dlidar -n 5 -o cat --no-pager 2>/dev/null || true)" \
            "The settings are in /etc/dlidar/dlidar.toml; after a change: sudo systemctl restart dlidar"
    fi
}

report_bluetooth() {
    if ! systemctl is-active --quiet bluetooth; then
        bad "Bluetooth: its service does not run" "sudo systemctl status bluetooth"
    elif ! ls "$ROOT"/sys/class/bluetooth/hci* > /dev/null 2>&1; then
        bad "Bluetooth: no adapter found" "Is it turned off in /boot/firmware/config.txt?"
    else
        ok "Bluetooth"
    fi
}

report_sensor() {
    local waited=0 connected address
    if ! nmcli -g connection.uuid connection show lidar > /dev/null 2>&1; then
        bad "sensor network: the connection \"lidar\" is missing" "Run this script again with sudo."
        return
    fi
    if ! eth_has_cable; then
        notice "sensor: not connected" "No signal on the Ethernet port. Check the sensor's power and cable, then run --check again."
        return
    fi
    address=$(ip -o -4 addr show dev "$ETH")
    if [[ $address != *" $HOST_IP/"* ]]; then
        bad "sensor network: $ETH does not have the address $HOST_IP" "sudo nmcli connection up lidar"
        return
    fi
    ok "sensor network: $ETH has $HOST_IP"
    while :; do
        connected=$(client status.get | json sensor.connected || true)
        [ "$connected" != True ] || break
        [ "$waited" -lt "$CHECK_WAIT" ] || break
        sleep 2
        waited=$((waited + 2))
    done
    if [ "$connected" = True ]; then
        ok "sensor: connected"
    else
        notice "sensor: not found${LIDAR_IP:+ at $LIDAR_IP}" \
            "Check its power and that the settings hold its address: 192.168.1.1XX, XX = the last two digits of its serial number."
    fi
}

# Asks the SSH server itself: a login without any method is refused with the
# list of those it accepts.
report_downloads() {
    local methods
    methods=$(ssh -o PreferredAuthentications=none -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null \
        -o LogLevel=ERROR -o ConnectTimeout=5 127.0.0.1 true 2>&1 < /dev/null | login_methods || true)
    if [ -z "$methods" ]; then
        bad "recordings download: the SSH server does not answer" "Switch it on: sudo systemctl enable --now ssh"
    elif [[ ,$methods, != *,password,* ]]; then
        notice "recordings download: SSH accepts no password, only: $methods" \
            "dMapper and WinSCP cannot log in with a user name and password."
    else
        ok "recordings download: SFTP with user name and password"
    fi
}

report_announcement() {
    if [ -f "$ANNOUNCEMENT" ] && systemctl is-active --quiet avahi-daemon; then
        ok "announced on the network as $(setting "$SETTINGS" phone name "$DEFAULT_NAME")"
    else
        bad "announcement: the scanner cannot be found by name on the network" "Run this script again with sudo."
    fi
}

report() {
    step "Report"
    report_service
    report_bluetooth
    report_sensor
    report_downloads
    report_announcement
    if [ "$FAILED" = yes ]; then
        say "Not everything works yet; see the lines marked FAILED."
        return 1
    fi
    say "The scanner is ready. Pair a phone: press the pairing button, or run /opt/dlidar/current/tools/pair.sh"
}

# ------------------------------------------------------------------------------

usage() { sed -n '2,15s/^# \{0,1\}//p' "${BASH_SOURCE[0]}"; }

main() {
    local check_only=no
    NAME=
    while [ $# -gt 0 ]; do
        case "$1" in
        --name)
            [ $# -ge 2 ] || stop "--name needs a name."
            NAME=$2
            python3 -I "$HERE/settings.py" name-ok "$NAME" || exit 1
            shift
            ;;
        --check) check_only=yes ;;
        -h | --help) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
        esac
        shift
    done

    if [ "$check_only" = yes ]; then
        [ -f "$SETTINGS" ] || stop "dLidar is not installed here by this script (no /etc/dlidar/dlidar.toml)."
        find_ethernet
        read_network "$SETTINGS"
        report
        return
    fi

    step "Checking the package and this Pi"
    check_user
    check_package
    VERSION=$(cat "$HERE/VERSION")
    check_system
    check_settings
    find_ethernet
    check_connection
    check_idle

    step "System packages"
    install_packages
    step "dLidar $VERSION"
    place_version
    write_settings
    make_recordings_folder
    write_rights
    keep_journal
    step "Bluetooth"
    set_up_bluetooth
    step "Sensor network on $ETH"
    set_up_network
    step "Announcement on the network"
    announce
    step "Service"
    switch_version
    start_service
    remove_old_versions
    report
}

main "$@"
