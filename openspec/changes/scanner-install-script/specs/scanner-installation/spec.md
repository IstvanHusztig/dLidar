# Spec Delta

## Purpose
Defines how a freshly flashed Raspberry Pi becomes a working dLidar scanner with one package and one script, so a scanner card can be made or replaced without setting anything up by hand.

## ADDED Requirements

### Requirement: One package holds everything of dLidar
One command on the development Pi SHALL produce a single package file with everything dLidar brings itself: program, library, default settings, service files, tools and install script. The file name SHALL carry the version the program reports. Installing SHALL need no source code, compiler or repository access on the scanner.

#### Scenario: Damaged package
- **WHEN** a file of the unpacked package is missing or changed
- **THEN** the install script stops and names it, before changing anything

### Requirement: Packages come from releases
The package command SHALL build only a released state: a commit of the `release` branch with a version tag and no uncommitted changes. For anything else it SHALL stop and name the reason, unless told to make a test package. A test package's version SHALL differ from every released version.

#### Scenario: Package of a release
- **WHEN** the package command runs on the commit released as `v27.1a`
- **THEN** it writes one file named after `v27.1a`, and the installed scanner reports `v27.1a` to the phone

#### Scenario: Not a release
- **WHEN** the package command runs on a commit without a version tag, or with uncommitted changes
- **THEN** it stops with that reason, and writes no package

#### Scenario: Test package
- **WHEN** a test package is asked for on a commit without a version tag
- **THEN** it is built, and its version holds the commit number

### Requirement: Unsuitable systems are refused unchanged
Before changing anything, the script SHALL check that it runs with `sudo` from a normal user, on a 64-bit Raspberry Pi 5 with a supported Raspberry Pi OS (Debian 12 or 13), with NetworkManager and one Ethernet port, and that the settings choose the Mid-360S. If a check fails it SHALL stop, name the check and the remedy, and leave the system as it was.

#### Scenario: Unsupported system
- **WHEN** the script runs on a 32-bit Raspberry Pi OS
- **THEN** it stops with a message that a 64-bit system is needed, and no file or setting has changed

#### Scenario: Settings for another sensor
- **WHEN** the settings choose a sensor other than the Mid-360S
- **THEN** the script stops and says it only sets up the Mid-360S

### Requirement: A hand-made setup is not replaced
The script SHALL refuse to run where a dLidar service that it did not install exists, and SHALL name the folder that service runs from.

#### Scenario: Run on the development Pi
- **WHEN** the script runs on the development Pi, whose service runs from the repository
- **THEN** it stops, names the repository folder, and the service keeps running

### Requirement: The connection in use is not cut
The script SHALL stop before changing anything when the user's remote session or the Pi's internet access runs over the Ethernet port the sensor needs, and SHALL tell the user to connect over Wi-Fi.

#### Scenario: Logged in over the Ethernet cable
- **WHEN** the script is started from an SSH session over the Ethernet port
- **THEN** it stops, explains that this port is for the sensor, and the session stays connected

### Requirement: A recording is never interrupted
When dLidar is recording, or saving a recording, the script SHALL stop without changing anything and tell the user to run it again afterwards.

#### Scenario: Update during a recording
- **WHEN** the script runs while a recording is in progress
- **THEN** it stops with that reason, and the recording continues

### Requirement: One run sets up the scanner
On a fresh supported system with internet access, one run SHALL install the missing system packages, the program, the settings, the recordings folder and the service. Afterwards dLidar SHALL run as the user who called `sudo`, and start at every boot without anyone logging in.

#### Scenario: Fresh card
- **WHEN** the script finishes on a freshly flashed card and the Pi is restarted
- **THEN** the phone app finds the scanner, and a recording started from the app is saved in the user's recordings folder

#### Scenario: No internet and a package missing
- **WHEN** a needed system package is missing and cannot be downloaded
- **THEN** the script stops, names the package and says that internet access is needed, before it changes the network or the service

### Requirement: Sensor network from the settings
The script SHALL set up the Ethernet port for the sensor from the addresses in the settings, permanently and without a cable plugged in. The sensor SHALL be reachable also when the Wi-Fi uses the same address range. The port SHALL never become the way to the internet, and no Wi-Fi network SHALL be changed.

#### Scenario: Wi-Fi in the sensor's address range
- **WHEN** the Wi-Fi is on 192.168.1.x, and the settings name the sensor's address 192.168.1.109
- **THEN** both the sensor and the other devices on the Wi-Fi are reachable

#### Scenario: Sensor address left empty
- **WHEN** the settings leave the sensor's address empty and the Wi-Fi uses the same address range
- **THEN** the script sets up the port, and warns that the sensor's address must be set in the settings

#### Scenario: Another address later
- **WHEN** the user changes the sensor's address in the settings and runs the script again
- **THEN** the port uses the new address and nothing remains of the old one

### Requirement: The phone's functions work after installation
After installation, the phone SHALL be able to pair, join the scanner to a Wi-Fi network, power it down, and read its log, including lines from before the last reboot. The rights for this SHALL be limited to the dLidar user. The log's size SHALL be limited.

#### Scenario: Log after a reboot
- **WHEN** the scanner is restarted and the phone pages back through the log
- **THEN** lines from before the restart are shown

#### Scenario: Wi-Fi from the phone
- **WHEN** the phone sends a network name and the right password
- **THEN** the scanner joins that network, and joins it again after a restart

### Requirement: Station name at installation
The script SHALL accept a station name, check it by the rules of `[phone] name`, and write it to the settings. Without one it SHALL keep the name already in the settings.

#### Scenario: Name given
- **WHEN** the script runs with the name `Scanner-1`
- **THEN** the phone sees `Scanner-1`, and recordings are named `Scanner-1-scan-<nr>`

#### Scenario: Invalid name
- **WHEN** the name is longer than 20 characters
- **THEN** the script stops with the rule, before changing anything

### Requirement: Running again is safe
Running the script again, with the same or another package, SHALL lead to the same result as one run with that package. It SHALL keep the settings, recordings, paired phones and Wi-Fi networks, and SHALL keep the version installed before, so its script can bring it back.

#### Scenario: Same package twice
- **WHEN** the script runs a second time with the same package
- **THEN** it succeeds, and no setting is changed or added twice

#### Scenario: Newer package
- **WHEN** a newer package is installed over an older one with changed settings
- **THEN** the new version runs with the changed settings, and the new default settings lie next to them for comparison

#### Scenario: Back to the version before
- **WHEN** the previous version's script is run
- **THEN** that version runs again

#### Scenario: Interrupted run
- **WHEN** the script is interrupted, or the power fails during a run
- **THEN** running it again completes the installation

### Requirement: The result is checked and reported
At the end the script SHALL check the service, the phone link, Bluetooth, the Ethernet address and the sensor, and print each as working or not, with the remedy. It SHALL exit with an error if anything but the sensor fails. A sensor that is not connected SHALL only be a notice. The same check SHALL be available alone, without changing anything.

#### Scenario: Installed without the sensor
- **WHEN** the installation runs on a Pi without the sensor plugged in
- **THEN** the report says that the sensor was not found and what to check, and the script ends successfully

#### Scenario: Service does not start
- **WHEN** the service stops at start because of an invalid setting
- **THEN** the report shows dLidar's own message with the line in the settings, and the script ends with an error
