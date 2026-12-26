#!/usr/bin/env python3
"""Runs installer/install.sh in a temporary root folder with stand-ins for the
system commands (fake_command.sh), and calls lib.sh and settings.py directly.

It proves the script's own logic: what it refuses, writes, keeps and repeats.
That the real NetworkManager, BlueZ and polkit accept the result is shown only
by an installation on a card.
"""
import os
import re
import shutil
import subprocess
import sys
import tempfile
import tomllib
import unittest
import xml.etree.ElementTree
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
FAKES = ("apt-get chown dpkg getent id ip journalctl ldd nmcli rfkill ss sync systemctl "
         "bluetoothctl pkill avahi-daemon ssh").split()
GOOD_LDD = "\tlibc.so.6 => /lib/libc.so.6 (0x1)\n"
CLIENT = '''import json, os, sys
f = os.path.join(os.environ["FAKE"], sys.argv[-1])
if "dlidar" not in open(os.path.join(os.environ["FAKE"], "active")).read().split() or not os.path.exists(f):
    sys.exit(1)
print(open(f).read())
'''


def write(path, text, mode=None):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write(text)
    if mode:
        os.chmod(path, mode)


def read(path):
    with open(path) as f:
        return f.read()


def lib(call, stdin=""):
    r = subprocess.run(["bash", "-c", f'. "{REPO}/installer/lib.sh"; {call}'],
                       input=stdin, capture_output=True, text=True)
    return r.returncode, r.stdout.strip()


class Scanner:
    """A pretended fresh Pi: a root folder, the commands' state, packages."""

    def __init__(self, folder):
        self.folder = folder
        self.root = os.path.join(folder, "root")
        self.fake = os.path.join(folder, "fake")
        self.bin = os.path.join(folder, "bin")
        os.makedirs(self.bin)
        for name in FAKES:
            os.symlink(os.path.join(HERE, "fake_command.sh"), os.path.join(self.bin, name))
        for name, text in {
            "uid": "0\n", "arch": "arm64\n", "ldd": GOOD_LDD, "ss": "", "calls": "",
            "devices": "wlan0:wifi\neth0:ethernet\nlo:loopback\n", "active": "NetworkManager\nbluetooth\navahi-daemon\n",
            "ssh": "scan@127.0.0.1: Permission denied (publickey,password).\n",
            "routes": "default via 192.168.1.1 dev wlan0 proto dhcp metric 600\n",
            "addresses": "3: wlan0    inet 192.168.1.106/24 scope global wlan0\n",
            "eth_address": "2: eth0    inet 192.168.1.5/32 scope global eth0\n",
            "info.get": '{"id":1,"ok":true,"result":{"version":"v1","hostname":"scanner"}}',
            "journal": "dlidar.toml:7: bad value\n",
        }.items():
            write(os.path.join(self.fake, name), text)
        self.status("idle", True)
        self.put("/proc/device-tree/model", "Raspberry Pi 5 Model B Rev 1.1\0")
        self.put("/etc/os-release", 'ID=debian\nVERSION_ID="13"\n')
        self.put("/etc/bluetooth/main.conf", "[General]\n#Name = BlueZ\n#ControllerMode = dual\n\n[Policy]\n")
        self.put("/sys/class/net/eth0/carrier", "1\n")
        self.put("/sys/class/bluetooth/hci0/x", "")
        self.put("/boot/firmware/config.txt", "arm_64bit=1\n#dtoverlay=disable-bt\n")
        for d in ("/etc/polkit-1/rules.d", "/home/scan"):
            os.makedirs(self.root + d)

    def copy(self, folder):
        """Another Pi in the same state."""
        shutil.copytree(self.folder, folder, symlinks=True, ignore=shutil.ignore_patterns("before"))
        other = object.__new__(Scanner)
        other.folder = folder
        other.root, other.fake, other.bin = (os.path.join(folder, x) for x in ("root", "fake", "bin"))
        return other

    def put(self, path, text):
        write(self.root + path, text)

    def get(self, path):
        return read(self.root + path)

    def set(self, name, text):
        write(os.path.join(self.fake, name), text)

    def status(self, state, connected):
        self.set("status.get", '{"id":1,"ok":true,"result":{"state":"%s","sensor":{"connected":%s}}}'
                 % (state, "true" if connected else "false"))

    def package(self, version, settings=None):
        """The real package's layout with a stand-in program and phone client."""
        p = os.path.join(self.folder, "dlidar-" + version)
        stand_in = os.path.join(self.folder, "stand-in")
        write(stand_in, "program " + version, 0o755)
        subprocess.run([REPO + "/installer/stage_package.sh", stand_in, stand_in, version, p], check=True)
        write(p + "/tools/phone_client.py", CLIENT)
        if settings:
            write(p + "/dlidar.toml.default", settings)
        subprocess.run("sha256sum $(find . -type f ! -name SHA256SUMS) > SHA256SUMS", shell=True, cwd=p, check=True)
        return p

    def run(self, package, *args, kill_at="", user="scan"):
        self.set("calls", "")
        env = {"PATH": self.bin + ":/usr/bin:/bin", "FAKE": self.fake, "KILL_AT": str(kill_at),
               "DLIDAR_TEST_ROOT": self.root, "DLIDAR_TEST_WAIT": "0", "SUDO_USER": user}
        r = subprocess.run(["bash", os.path.join(package, "install.sh"), *args], env=env,
                           capture_output=True, text=True, start_new_session=True, timeout=60)
        r.text = r.stdout + r.stderr
        return r

    def calls(self):
        return read(os.path.join(self.fake, "calls")).splitlines()

    def tree(self):
        """Every file, link and folder of the root with its content and mode."""
        out = {}
        for d, dirs, files in os.walk(self.root):
            for name in dirs + files:
                p = os.path.join(d, name)
                key = os.path.relpath(p, self.root)
                if os.path.islink(p):
                    out[key] = "-> " + os.readlink(p)
                elif os.path.isdir(p):
                    out[key] = "folder"
                else:
                    out[key] = (oct(os.stat(p).st_mode & 0o777), read(p))
        return out

    def announced(self):
        """What the announcement says: name, type, port and the TXT records."""
        s = xml.etree.ElementTree.fromstring(self.get("/etc/avahi/services/dlidar.service"))
        return [s.findtext("name"), s.findtext("service/type"), s.findtext("service/port"),
                *(t.text for t in s.findall("service/txt-record"))]

    def network(self):
        """The fields of the connection lidar, as nmcli got them."""
        f = read(os.path.join(self.fake, "lidar")).split("\n")[:-1]
        return dict(zip(f[::2], f[1::2]))


class InstallerTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.pi = Scanner(self.tmp.name)

    def good(self, r):
        self.assertEqual(r.returncode, 0, r.text)
        return r

    def refused(self, message, package=None, *args, **kw):
        before = self.pi.tree()
        r = self.pi.run(package or self.pi.package("v1"), *args, **kw)
        self.assertEqual(r.returncode, 1, r.text)
        self.assertIn(message, r.text)
        self.assertEqual(self.pi.tree(), before, "a refusal must change nothing")
        for call in self.pi.calls():
            self.assertNotRegex(call, r"^(apt-get|chown|rfkill)|enable|restart|connection (add|modify|up)")


class Decisions(unittest.TestCase):
    def test_system(self):
        good = "Raspberry Pi 5 Model B Rev 1.1"
        for args, why in [
            (("arm64", good, "debian", "12"), ""), (("arm64", good, "debian", "13"), ""),
            (("armhf", good, "debian", "12"), "64-bit"), (("arm64", good, "debian", "11"), "Unsupported"),
            (("arm64", good, "debian", "14"), "Unsupported"), (("arm64", good, "ubuntu", "24.04"), "Unsupported"),
            (("arm64", "Raspberry Pi 4 Model B", "debian", "12"), "not a Raspberry Pi 5"),
            (("arm64", "", "debian", "12"), "unknown computer"),
        ]:
            out = lib("unsupported_system " + " ".join(f"'{a}'" for a in args))[1]
            self.assertTrue(why in out and bool(why) == bool(out), (args, out))

    def test_user(self):
        for name, ok in [("scan", True), ("vs2022", True), ("_a-b", True), ("root", False), ("", False),
                         ("Scan", False), ('a"b', False), ("a b", False), ("1a", False), ("a" * 33, False)]:
            self.assertEqual(lib(f"user_ok '{name}'")[0] == 0, ok, name)

    def test_network_plan(self):
        self.assertEqual(lib("network_addresses 192.168.1.109 192.168.1.5")[1], "192.168.1.5/32")
        self.assertEqual(lib("network_routes 192.168.1.109 192.168.1.5")[1], "192.168.1.109/32 src=192.168.1.5")
        self.assertEqual(lib("network_addresses '' 192.168.1.50")[1], "192.168.1.50/24")
        self.assertEqual(lib("network_routes '' 192.168.1.50"), (0, ""))
        for other, same in [("192.168.1.106/24", True), ("192.168.1.7", True), ("192.168.10.1/24", False), ("", False)]:
            self.assertEqual(lib(f"same_range 192.168.1.5 {other}")[0] == 0, same, other)

    def test_defaults_are_the_programs(self):
        config, script = read(REPO + "/src/app/device_config.h"), read(REPO + "/installer/install.sh")
        self.assertEqual(re.search(r'kLivoxHostIp = "([^"]+)"', config).group(1),
                         re.search(r"^DEFAULT_HOST_IP=(\S+)", script, re.M).group(1))
        sensor = re.search(r"SensorKind sensor = SensorKind::(\w+);", read(REPO + "/src/app/settings.h"))
        self.assertEqual(re.search(r'kBleName = "([^"]+)"', config).group(1),
                         re.search(r"^DEFAULT_NAME=(\S+)", script, re.M).group(1))
        self.assertEqual((sensor.group(1), re.search(r"^DEFAULT_SENSOR=(\S+)", script, re.M).group(1)),
                         ("LivoxMid360s", "livox_mid360s"))

    def test_default_route(self):
        wifi, eth = "default via 1.1.1.1 dev wlan0 proto dhcp metric 600\n", "default via 2.2.2.2 dev eth0 metric 100\n"
        for routes, dev in [(wifi, "wlan0"), (wifi + eth, "eth0"), (eth + wifi, "eth0"), ("", ""),
                            (wifi + "default dev usb0 scope link\n", "usb0")]:
            self.assertEqual(lib("default_route_device", routes)[1], dev, routes)

    def test_ssh(self):
        def session(local, program="sshd"):
            return f'0 0 {local}:22 10.0.0.9:50000 users:(("{program}",pid=7,fd=4))\n'
        for text, hit in [(session("192.168.7.20"), True), (session("[::ffff:192.168.7.20]"), True),
                          (session("[fe80::1%eth0]"), True), (session("192.168.7.20", "sshd-session"), True),
                          (session("192.168.7.2"), False), (session("192.168.1.106"), False),
                          (session("192.168.7.20", "dLidar"), False), ("", False),
                          (session("192.168.7.20") + session("192.168.1.106"), True)]:
            self.assertEqual(lib("ssh_on_address 192.168.7.20 fe80::1", text)[0] == 0, hit, text)

    def test_login_methods(self):
        for text, methods in [("a@127.0.0.1: Permission denied (publickey,password).\n", "publickey,password"),
                              ("a@127.0.0.1: Permission denied (publickey).\n", "publickey"),
                              ("ssh: connect to host 127.0.0.1 port 22: Connection refused\n", ""), ("", "")]:
            self.assertEqual(lib("login_methods", text), (0, methods))

    def test_boot_lines(self):
        text = ("#dtoverlay=disable-bt\ndtoverlay=vc4-kms-v3d\ndtoverlay=uart0\n"
                "dtoverlay=disable-bt-pi5\ndtoverlay=uart0-pi5,ctsrts\n")
        self.assertEqual(lib("blocking_boot_lines", text)[1], "dtoverlay=disable-bt-pi5\ndtoverlay=uart0-pi5,ctsrts")

    def test_bluetooth_mode(self):
        for line in ("#ControllerMode = dual", "ControllerMode = le", "ControllerMode=bredr"):
            self.assertEqual(lib("le_only", f"[General]\n{line}\n#Name = x\n"),
                             (0, "[General]\nControllerMode = le\n#Name = x"))
        self.assertEqual(lib("le_only", "[General]\n")[0], 3)

    def test_station_name(self):
        def run(*a):
            return subprocess.run([sys.executable, "-I", REPO + "/installer/settings.py", *a],
                                  capture_output=True, text=True)
        for name, ok in [("A", True), ("Scanner-1", True), ("x" * 20, True), ("", False), ("x" * 21, False),
                         ("Zsófi", False), ("a\tb", False), ('a "b" \\c', True)]:
            self.assertEqual(run("name-ok", name).returncode == 0, ok, name)
        old = read(REPO + "/dlidar.toml")
        for name in ("Scanner-1", 'a "b" \\c'):
            new = run("with-name", REPO + "/dlidar.toml", name).stdout
            self.assertEqual(tomllib.loads(new)["phone"]["name"], name)
            changed = [a for a, b in zip(old.splitlines(), new.splitlines()) if a != b]
            self.assertEqual((len(changed), len(old.splitlines())), (1, len(new.splitlines())))
        with tempfile.TemporaryDirectory() as d:
            for text in ("[phone]\nble = true\n", "[device]\n", "[phone]\n[x]\nname = \"other\"\n"):
                write(d + "/s", text)
                self.assertEqual(tomllib.loads(run("with-name", d + "/s", "N").stdout)["phone"]["name"], "N")


class Refusals(InstallerTest):
    def test_system_and_user(self):
        for name, text, message in [("arch", "armhf\n", "64-bit"), ("uid", "1000\n", "with sudo"),
                                    ("active", "bluetooth\n", "NetworkManager does not run"),
                                    ("devices", "wlan0:wifi\n", "No Ethernet port"),
                                    ("devices", "eth0:ethernet\neth1:ethernet\n", "More than one Ethernet port")]:
            with self.subTest(message), tempfile.TemporaryDirectory() as d:
                self.pi = Scanner(d)
                self.pi.set(name, text)
                self.refused(message)
        self.pi = Scanner(tempfile.mkdtemp(dir=self.tmp.name))
        self.refused("with sudo as the user", user="root")

    def test_boot_configuration(self):
        self.pi.put("/boot/firmware/config.txt", "dtoverlay=disable-bt\n")
        self.refused("dtoverlay=disable-bt")

    def test_damaged_package(self):
        p = self.pi.package("v1")
        write(p + "/bin/dLidar", "broken")
        self.refused("bin/dLidar: FAILED", p)
        os.remove(p + "/bin/dLidar")
        self.refused("bin/dLidar", p)

    def test_newer_build_system(self):
        self.pi.set("ldd", "dLidar: /lib/libc.so.6: version `GLIBC_2.41' not found (required by dLidar)\n")
        self.refused("GLIBC_2.41")

    def test_other_sensor(self):
        self.refused("only sets up the Mid-360S", self.pi.package("v1", '[device]\nsensor = "other"\n'))

    def test_hand_made_setup(self):
        self.pi.put("/etc/systemd/system/dlidar.service",
                    "WorkingDirectory=/home/dev/dLidar\nExecStart=/home/dev/dLidar/bin/dLidar\n")
        self.refused("/home/dev/dLidar")

    def test_connection_over_ethernet(self):
        self.pi.set("ss", '0 0 192.168.7.20:22 192.168.7.9:50000 users:(("sshd",pid=7,fd=4))\n')
        self.refused("connected over the Ethernet port")
        self.pi.set("ss", "")
        self.pi.set("routes", "default via 192.168.7.1 dev eth0 proto dhcp metric 100\n")
        self.refused("internet access runs over the Ethernet port", self.tmp.name + "/dlidar-v1")

    def test_recording(self):
        p = self.pi.package("v1")
        self.pi.set("active", "NetworkManager\nbluetooth\ndlidar\n")
        for state in ("recording", "preparing", "finalizing"):
            self.pi.status(state, True)
            self.refused("busy with a recording", p)
        os.remove(self.pi.fake + "/status.get")
        self.refused("does not answer", p)

    def test_name(self):
        self.refused("1 to 20 characters", None, "--name", "x" * 21)


class Installation(InstallerTest):
    def test_fresh_card(self):
        r = self.good(self.pi.run(self.pi.package("v1"), "--name", "Scanner-1"))
        self.assertIn("The scanner is ready", r.text)
        unit = self.pi.get("/etc/systemd/system/dlidar.service")
        for line in ("User=scan", "WorkingDirectory=/opt/dlidar/current", "ExecStart=/opt/dlidar/current/bin/dLidar"):
            self.assertIn("\n" + line + "\n", unit)
        self.assertEqual(self.pi.get("/opt/dlidar/current/bin/dLidar"), "program v1")
        self.assertEqual(os.readlink(self.pi.root + "/opt/dlidar/current/dlidar.toml"), "/etc/dlidar/dlidar.toml")
        self.assertEqual(tomllib.loads(self.pi.get("/etc/dlidar/dlidar.toml"))["phone"]["name"], "Scanner-1")
        self.assertTrue(os.path.isdir(self.pi.root + "/home/scan/PointCloudDump"))
        for rule in ("40-dlidar-network.rules", "50-dlidar-poweroff.rules"):
            self.assertIn('subject.user == "scan"', self.pi.get("/etc/polkit-1/rules.d/" + rule))
        self.assertIn("\nControllerMode = le\n", self.pi.get("/etc/bluetooth/main.conf"))
        self.assertIn("#ControllerMode = dual", self.pi.get("/etc/bluetooth/main.conf.before-dlidar"))
        self.assertIn("Storage=persistent", self.pi.get("/etc/systemd/journald.conf.d/90-dlidar.conf"))
        self.assertEqual(set(read(self.pi.fake + "/enabled").split()), {"dlidar", "bluetooth", "avahi-daemon"})
        self.assertEqual(self.pi.announced(), ["Scanner-1", "_dlidar._tcp", "22", "v=1", "path=PointCloudDump"])
        self.assertNotIn("scan", self.pi.get("/etc/avahi/services/dlidar.service").replace("scanner", ""), "the user name")
        n = self.pi.network()
        self.assertEqual((n["ipv4.addresses"], n["ipv4.routes"], n["ipv4.never-default"]),
                         ("192.168.1.5/32", "192.168.1.109/32 src=192.168.1.5", "yes"))
        self.assertFalse([c for c in self.pi.calls() if c.startswith("apt-get")], "nothing was missing")

    def test_second_run_changes_nothing(self):
        p = self.pi.package("v1")
        self.good(self.pi.run(p, "--name", "Scanner-1"))
        tree, network = self.pi.tree(), self.pi.network()
        self.good(self.pi.run(p))
        self.assertEqual((self.pi.tree(), self.pi.network()), (tree, network))

    def test_announced_name(self):
        p = self.pi.package("v1")
        for name in ("Mine", 'a <b> & "c" %h', "Other"):
            self.good(self.pi.run(p, "--name", name))
            self.assertEqual(self.pi.announced()[0], name)
        s = self.pi.get("/etc/dlidar/dlidar.toml")
        self.pi.put("/etc/dlidar/dlidar.toml", s.replace('name = "Other"', 'name = "By hand"'))
        self.good(self.pi.run(p))
        self.assertEqual(self.pi.announced()[0], "By hand")
        self.pi.put("/etc/dlidar/dlidar.toml", s.replace('name = "Other"', ""))
        self.good(self.pi.run(p))
        self.assertEqual(self.pi.announced()[0], "dLidar")

    def test_missing_package(self):
        os.rename(self.pi.root + "/etc/polkit-1/rules.d", self.pi.root + "/etc/polkit-1/away")
        self.pi.set("offline", "")
        p = self.pi.package("v1")
        before = self.pi.tree()
        r = self.pi.run(p)
        self.assertEqual(r.returncode, 1)
        self.assertIn("polkitd", r.text)
        self.assertIn("internet access", r.text)
        self.assertEqual(self.pi.tree(), before)
        self.assertFalse([c for c in self.pi.calls() if "connection" in c or "restart" in c])
        os.remove(self.pi.fake + "/offline")
        self.good(self.pi.run(p))

    def test_update_and_back(self):
        v1 = self.pi.package("v1")
        self.good(self.pi.run(v1, "--name", "Mine"))
        self.pi.put("/home/scan/PointCloudDump/Mine-scan-0001/lidar0001.laz", "points")
        v2 = self.pi.package("v2", read(REPO + "/dlidar.toml") + "# new\n")
        self.good(self.pi.run(v2))
        self.assertEqual(self.pi.get("/opt/dlidar/current/bin/dLidar"), "program v2")
        self.assertEqual(tomllib.loads(self.pi.get("/etc/dlidar/dlidar.toml"))["phone"]["name"], "Mine")
        self.assertNotIn("# new", self.pi.get("/etc/dlidar/dlidar.toml"))
        self.assertIn("# new", self.pi.get("/etc/dlidar/dlidar.toml.default"))
        self.assertEqual(self.pi.get("/home/scan/PointCloudDump/Mine-scan-0001/lidar0001.laz"), "points")
        self.good(self.pi.run(self.pi.root + "/opt/dlidar/previous"))
        self.assertEqual(self.pi.get("/opt/dlidar/current/bin/dLidar"), "program v1")
        self.assertEqual(self.pi.get("/opt/dlidar/previous/bin/dLidar"), "program v2")
        self.good(self.pi.run(self.pi.package("v3")))
        self.assertEqual(sorted(os.listdir(self.pi.root + "/opt/dlidar/releases")), ["v1", "v3"])

    def test_damaged_installation_is_repaired(self):
        p = self.pi.package("v1")
        self.good(self.pi.run(p))
        tree = self.pi.tree()
        self.pi.put("/opt/dlidar/releases/v1/bin/dLidar", "broken")
        self.good(self.pi.run(p))
        self.assertEqual(self.pi.tree(), tree)

    def test_sensor_address_changed(self):
        p = self.pi.package("v1")
        self.good(self.pi.run(p))
        s = self.pi.get("/etc/dlidar/dlidar.toml")
        self.pi.put("/etc/dlidar/dlidar.toml", s.replace("192.168.1.109", "192.168.1.142"))
        self.good(self.pi.run(p))
        self.assertEqual(self.pi.network()["ipv4.routes"], "192.168.1.142/32 src=192.168.1.5")
        self.pi.put("/etc/dlidar/dlidar.toml", s.replace("192.168.1.109", ""))
        r = self.good(self.pi.run(p))
        n = self.pi.network()
        self.assertEqual((n["ipv4.addresses"], n["ipv4.routes"]), ("192.168.1.5/24", ""))
        self.assertIn("WARNING: the Wi-Fi uses the sensor's address range", r.text)
        self.pi.set("addresses", "3: wlan0    inet 10.0.0.7/24 scope global wlan0\n")
        self.assertNotIn("WARNING", self.good(self.pi.run(p)).text)

    def power_cuts(self, old, new):
        """Killed at each call to a system command, then run again: always the
        same end as undisturbed, and `current` never points to a broken version."""
        if old:
            self.good(self.pi.run(self.pi.package(old), "--name", "Mine"))
        before = self.pi.copy(self.tmp.name + "/before")
        self.good(self.pi.run(self.pi.package(new)))
        steps, want = len(self.pi.calls()), self.pi.tree()
        self.assertGreater(steps, 20)

        def cut(n):
            with tempfile.TemporaryDirectory() as d:
                pi = before.copy(d + "/pi")
                p = pi.package(new)
                self.assertEqual(pi.run(p, kill_at=n).returncode, -9, n)
                if old or os.path.lexists(pi.root + "/opt/dlidar/current"):
                    self.assertRegex(pi.get("/opt/dlidar/current/bin/dLidar"), "^program v[12]$", f"cut at call {n}")
                self.good(pi.run(p))
                self.assertEqual(pi.tree(), want, f"cut at call {n}")

        with ThreadPoolExecutor(3) as pool:
            list(pool.map(cut, range(1, steps + 1)))

    def test_power_cut_on_a_fresh_card(self):
        self.power_cuts(None, "v1")

    def test_power_cut_during_an_update(self):
        self.power_cuts("v1", "v2")


class Report(InstallerTest):
    def installed(self):
        p = self.pi.package("v1")
        self.good(self.pi.run(p))
        return p

    def test_check_changes_nothing(self):
        self.refused("not installed here", None, "--check")
        p = self.tmp.name + "/dlidar-v1"
        self.good(self.pi.run(p))
        before = self.pi.tree()
        r = self.good(self.pi.run(p, "--check"))
        self.assertEqual(r.text.count("  ok  "), 6, r.text)
        self.assertEqual(self.pi.tree(), before)
        self.assertFalse([c for c in self.pi.calls() if "restart" in c or " up " in c or "modify" in c])

    def test_no_sensor(self):
        self.pi.status("idle", False)
        self.assertIn("sensor: not found at 192.168.1.109", self.good(self.pi.run(self.pi.package("v1"))).text)
        self.pi.put("/sys/class/net/eth0/carrier", "0\n")
        r = self.good(self.pi.run(self.tmp.name + "/dlidar-v1"))
        self.assertIn("sensor: not connected", r.text)
        self.assertNotIn("nmcli -w 20 connection up lidar", self.pi.calls())

    def test_downloads(self):
        p = self.installed()
        self.assertIn("ok       recordings download", self.good(self.pi.run(p, "--check")).text)
        self.pi.set("ssh", "scan@127.0.0.1: Permission denied (publickey).\n")
        self.assertIn("SSH accepts no password, only: publickey", self.good(self.pi.run(p, "--check")).text)
        self.pi.set("ssh", "ssh: connect to host 127.0.0.1 port 22: Connection refused\n")
        r = self.pi.run(p, "--check")
        self.assertEqual(r.returncode, 1)
        self.assertIn("sudo systemctl enable --now ssh", r.text)
        self.assertFalse([c for c in self.pi.calls() if re.search(r"systemctl (enable|start|restart)", c)])
        self.pi.set("ssh", "scan@127.0.0.1: Permission denied (publickey,password).\n")
        os.remove(self.pi.root + "/etc/avahi/services/dlidar.service")
        r = self.pi.run(p, "--check")
        self.assertEqual(r.returncode, 1)
        self.assertIn("cannot be found by name", r.text)

    def test_failures(self):
        p = self.installed()
        self.pi.set("dlidar_fails", "")
        self.pi.set("active", "NetworkManager\nbluetooth\navahi-daemon\n")
        r = self.pi.run(p)
        self.assertEqual(r.returncode, 1)
        self.assertIn("dlidar.toml:7: bad value", r.text)
        self.pi.set("active", "NetworkManager\ndlidar\n")
        self.assertIn("Bluetooth: its service does not run", self.pi.run(p, "--check").text)
        self.pi.set("eth_address", "")
        r = self.pi.run(p, "--check")
        self.assertEqual(r.returncode, 1)
        self.assertIn("eth0 does not have the address 192.168.1.5", r.text)


if __name__ == "__main__":
    unittest.main()
