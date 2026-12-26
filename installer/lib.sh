# shellcheck shell=bash
# The installer's decisions, without side effects: each function answers from
# its arguments (or stdin) alone, so the tests can call them directly.
# Sourced by install.sh.

# unsupported_system ARCH MODEL OS_ID OS_VERSION: prints why dLidar cannot be
# installed there; nothing if it can.
unsupported_system() {
    local arch=$1 model=$2 os=$3 version=$4
    case "$model" in
    "Raspberry Pi 5"*) ;;
    *) echo "This is not a Raspberry Pi 5 (${model:-unknown computer})."; return ;;
    esac
    [ "$arch" = arm64 ] || { echo "This is a $arch system; dLidar needs the 64-bit Raspberry Pi OS."; return; }
    case "$os $version" in
    "debian 12" | "debian 13") ;;
    *) echo "Unsupported system ($os $version); dLidar needs Raspberry Pi OS based on Debian 12 or 13." ;;
    esac
}

# user_ok NAME: a normal Linux user name (it ends up inside the polkit rules).
user_ok() {
    [[ $1 =~ ^[a-z_][a-z0-9_-]{0,31}$ ]] && [ "$1" != root ]
}

# network_addresses LIDAR_IP HOST_IP / network_routes LIDAR_IP HOST_IP: the
# sensor port's address and route. With the sensor's address known, a single
# address and a route to that one address, so a Wi-Fi in the same range keeps
# its own; else the whole range.
network_addresses() {
    if [ -n "$1" ]; then echo "$2/32"; else echo "$2/24"; fi
}
network_routes() {
    [ -z "$1" ] || echo "$1/32 src=$2"
}

# same_range IP ADDRESS...: whether one of the IPv4 ADDRESSes (with or without
# /prefix) is in the /24 of IP.
same_range() {
    local ip=$1 a
    shift
    for a in "$@"; do
        [ "${a%.*}" = "${ip%.*}" ] && return 0
    done
    return 1
}

# default_route_device: the device of the best default route in
# `ip -o route show default` on stdin (lowest metric; none means 0).
default_route_device() {
    awk '{ dev = ""; metric = 0
           for (i = 1; i < NF; i++) { if ($i == "dev") dev = $(i + 1); if ($i == "metric") metric = $(i + 1) }
           if (dev != "" && (best == "" || metric + 0 < low)) { best = dev; low = metric + 0 } }
         END { if (best != "") print best }'
}

# ssh_on_address ADDRESS...: whether a session of the SSH server in
# `ss -tnpH state established` on stdin arrives at one of the ADDRESSes.
ssh_on_address() {
    local own=" $* " recv send local_end rest address found=1
    while read -r recv send local_end rest; do
        [[ $rest == *'"sshd'* ]] || continue
        address=${local_end%:*}
        address=${address#[}
        address=${address%]}
        address=${address#::ffff:}
        address=${address%%%*}
        [[ $own != *" $address "* ]] || found=0 # reads on: ss must not lose its reader
    done
    return $found
}

# blocking_boot_lines: the active lines of config.txt on stdin that turn
# Bluetooth off or take the pairing button's pin (GPIO 17).
blocking_boot_lines() {
    grep -E '^[[:space:]]*dtoverlay=(disable-bt|uart0[^#]*ctsrts)' || true
}

# login_methods: the login methods the SSH server accepts, from the refusal
# "user@host: Permission denied (publickey,password)." on stdin.
login_methods() {
    sed -n 's/.*Permission denied (\(.*\))\..*/\1/p'
}

# le_only: /etc/bluetooth/main.conf on stdin with ControllerMode = le.
le_only() {
    awk '!done && /^#?[[:space:]]*ControllerMode[[:space:]]*=/ { print "ControllerMode = le"; done = 1; next }
         { line[++n] = $0; print }
         END { if (!done) exit 3 }'
}
