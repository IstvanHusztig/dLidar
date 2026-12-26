# dLidar installer

Turns a Raspberry Pi 5 with a fresh Raspberry Pi OS (64-bit) into a dLidar scanner. The full guide is "Setting up a scanner" in `docs/manual.html`.

**On the scanner**, logged in over Wi-Fi (the Ethernet port is the sensor's):

```bash
tar xzf dlidar-<version>-arm64.tar.gz
cd dlidar-<version>
sudo ./install.sh --name Scanner-1    # the name the phone shows, up to 20 characters
```

It ends with a report of what works. Afterwards:

| To | Do |
|---|---|
| see what works | `/opt/dlidar/current/install.sh --check` |
| pair a phone | press the pairing button, or `/opt/dlidar/current/tools/pair.sh` |
| change a setting | edit `/etc/dlidar/dlidar.toml`, then `sudo /opt/dlidar/current/install.sh` |
| update | install a newer package the same way; settings and recordings stay |
| go back to the version before | `sudo /opt/dlidar/previous/install.sh` |

**On the development Pi**, to make a package (it lands in `installer/packages/`):

```bash
installer/make_package.sh          # of a release (docs/releasing.md)
installer/make_package.sh --test   # of the working tree, to try it out
```
