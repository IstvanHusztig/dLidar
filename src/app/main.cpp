// bin/dLidar: the composition root of the scanning device. Reads the device
// settings, builds the adapters (the chosen sensor, recording files, push
// button, status LED, console) and wires them to the core (ScannerController).
//
// Service mode (the default, started by systemd): waits for the push button;
// a short press starts a recording, the next one saves it, a long press saves
// and powers down. A signal saves a running recording and exits. --once: one
// recording at once, ended by a signal (tests over SSH). --finalize: only
// finish a leftover recording.
//
//   dLidar [--config PATH] [--once | --finalize] [--imu-time=auto|sensor|host]
#include "adapters/console/console_events.h"
#include "adapters/gpio/button_input.h"
#include "adapters/gpio/gpio_line.h"
#include "adapters/gpio/status_led.h"
#include "adapters/journal/journal_reader.h"
#include "adapters/networkmanager/command_runner.h"
#include "adapters/networkmanager/nmcli_wifi.h"
#include "adapters/phone/phone_link.h"
#include "adapters/phone/socket_transport.h"
#include "adapters/storage/file_recording_storage.h"
#include "adapters/storage/file_scan_store.h"
#include "app/button_commands.h"
#include "app/deferred_sensor.h"
#include "app/pairing_button_commands.h"
#include "app/power.h"
#include "app/power_down.h"
#include "app/sensor_factory.h"
#include "app/settings.h"
#include "app/signals.h"
#include "application/device/event_hub.h"
#include "application/device/scanner_controller.h"
#include "application/remote/device_api.h"
#include "application/remote/scans.h"
#include "application/remote/wifi_setup.h"
#include "domain/recording/recording_info.h"
#include "dlidar_version.h"

#include <cstdlib>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <unistd.h>

namespace
{
// Added to every IMU timestamp. Leave 0 unless the field check
// (docs/imu_lidar_time_alignment.md) measures a constant residual offset.
const int64_t kImuOffsetNs = 0;

const char *const kUsage = "usage: dLidar [--config PATH] [--once | --finalize] [--imu-time=auto|sensor|host]";

std::string OutputDirectory()
{
	const char *linuxUser = getenv("USER");
	return std::string("/home/") + (linuxUser ? linuxUser : "") + "/PointCloudDump/";
}

// The host name up to the first '.', for info.get; empty if it cannot be read.
std::string ShortHostname()
{
	char name[256] = {};
	if (gethostname(name, sizeof name - 1) != 0)
		return "";
	std::string s = name;
	return s.substr(0, s.find('.'));
}
} // namespace

int main(int argc, char *argv[])
{
	InstallSignalHandlers();

	std::string config_path;
	bool finalize = false, once = false;
	std::optional<dlidar::ImuTimeline::Mode> imu_time;
	for (int i = 1; i < argc; i++)
	{
		std::string arg = argv[i];
		if (arg == "--config" && i + 1 < argc)
			config_path = argv[++i];
		else if (arg.compare(0, 9, "--config=") == 0)
			config_path = arg.substr(9);
		else if (arg == "--finalize")
			finalize = true;
		else if (arg == "--once")
			once = true;
		else if (arg == "--imu-time=auto")
			imu_time = dlidar::ImuTimeline::Mode::Auto;
		else if (arg == "--imu-time=sensor")
			imu_time = dlidar::ImuTimeline::Mode::Sensor;
		else if (arg == "--imu-time=host")
			imu_time = dlidar::ImuTimeline::Mode::HostAligned;
		else
		{
			std::cerr << kUsage << std::endl;
			return 2;
		}
	}
	if (once && finalize)
	{
		std::cerr << kUsage << std::endl;
		return 2;
	}

	// The settings come first: a bad file stops before anything is touched.
	DeviceSettings settings = DefaultSettings();
	std::string error;
	bool explicit_path = !config_path.empty();
	if (!LoadSettings(explicit_path ? config_path : DefaultSettingsPath(), explicit_path, settings, error))
	{
		std::cerr << error << std::endl;
		return 2;
	}
	std::cerr << "settings: " << settings.source << " (sensor " << SensorKindName(settings.sensor) << ")" << std::endl;

	// Each recording goes into its own folder <station>-scan-<nr> in
	// OutputDirectory(), named after the scanner ([phone] name, the name it
	// advertises over Bluetooth), described by the chosen sensor's profile
	// (its diagnostics rows go to packetstateNNNN.tsv).
	dlidar::FileRecordingStorage storage(OutputDirectory(), ProfileFor(settings), AllProfiles(), settings.phone.name);
	if (finalize)
	{
		// Only convert an interrupted recording in place, no capture.
		return storage.RecoverLeftovers(false) ? 0 : 1;
	}

	dlidar::SessionConfig config;
	config.timing.imu_offset_ns = kImuOffsetNs;
	config.timing.mode = imu_time ? *imu_time : settings.imu_time;
	config.setup.mount = settings.Mount(); // a proper rotation (checked by the settings)
	config.target_chunks = 0; // no limit: a recording ends on a stop, a failure or low disk space
	config.passage = settings.blind_passage; // the blind-passage detector (openspec blind-passage-warning)

	// A recording that was killed or lost power is finalized first: inside
	// its scan folder, or (older builds' flat files) into its own
	// recovered_<time> subdirectory, so the new recording does not mix with it.
	if (!storage.RecoverLeftovers(true))
	{
		std::cerr << "Could not finalize the previous recording; fix that first (or run with --finalize)." << std::endl;
		return 1;
	}

	// The push button (service mode): a problem with it stops here, before
	// the sensor is touched.
	std::unique_ptr<dlidar::gpio::GpioLine> button_line;
	if (!once)
	{
		button_line = dlidar::gpio::GpioLine::OpenButton(settings.gpio.button_gpio, error);
		if (!button_line)
		{
			std::cerr << "Cannot use the push button on GPIO " << settings.gpio.button_gpio << " ([button] gpio): " << error
					  << std::endl;
			if (error.find("busy") != std::string::npos)
				std::cerr << "Is dLidar already running as the service? Stop it first: sudo systemctl stop dlidar"
						  << std::endl;
			return 2;
		}
	}
	// The pairing button is optional too (service mode): without it the
	// pairing window still opens with tools/pair.sh.
	std::unique_ptr<dlidar::gpio::GpioLine> pairing_line;
	if (!once)
	{
		pairing_line = dlidar::gpio::GpioLine::OpenButton(settings.gpio.pairing_button_gpio, error);
		if (!pairing_line)
			std::cerr << "WARNING: no pairing button on GPIO " << settings.gpio.pairing_button_gpio
					  << " ([pairing_button] gpio): " << error << "; tools/pair.sh still opens the pairing window"
					  << std::endl;
	}
	// The status LED is optional: without it the recordings still work.
	std::unique_ptr<dlidar::gpio::GpioLine> led_line = dlidar::gpio::GpioLine::OpenLed(settings.gpio.led_gpio, error);
	if (!led_line)
		std::cerr << "WARNING: no status LED on GPIO " << settings.gpio.led_gpio << " ([led] gpio): " << error << std::endl;

	// The phone link and buttons must work even with the sensor unplugged.
	// Open the SDK on each recording's Prepare, where a failure becomes an
	// Error state and the next start retries with the current network. Between
	// recordings the sensor is watched: its state reaches the phone, and a
	// Mid-360S left sampling is set to idle (openspec scanner-recovery).
	auto sensor = std::make_unique<DeferredSensor>([settings](std::string &why) { return OpenSensor(settings, why); },
	                                               true // watch the sensor between recordings
	);

	// Output channels: the console, the status LED (own thread, never delays
	// a recording), and below the phone link (hub.AddAsync).
	dlidar::ConsoleEvents console(SensorShortName(settings));
	dlidar::EventHub hub;
	hub.AddSync(console);
	std::shared_ptr<dlidar::gpio::StatusLed> led;
	if (led_line)
	{
		led = std::make_shared<dlidar::gpio::StatusLed>(std::move(led_line));
		hub.AddAsync(led);
	}

	// A stop during recovery or the sensor set-up: no recording (it would
	// leave an empty file pair that dMapper reads).
	if (StopRequested())
	{
		sensor->Stop();
		return 0;
	}

	{
		// Input channels: SIGINT/SIGTERM/SIGHUP (the stop flag, which also
		// ends a running recording), the push button, and the phone link's
		// recording.start / recording.stop / system.shutdown (through DeviceApi).
		dlidar::ScannerController controller(*sensor, storage, hub, config, &StopRequested());
		// The phone's system.shutdown: save any recording, then power down,
		// like the button's long press, in the background.
		PowerDown power_down(controller, PowerOff);

		// The phone link: its own thread, the local socket and Bluetooth LE
		// ([phone] ble, name); an input (start, stop, Wi-Fi) and an output channel
		// on the hub. The pairing window opens on the pairing button,
		// SIGUSR1 or SIGUSR2 (forget first). A problem only warns.
		dlidar::DeviceApi api(controller, &storage,
							  {DLIDAR_VERSION, SensorKindName(settings.sensor), ProfileFor(settings).sensor_model,
							   dlidar::kRecordingFormatVersion, ShortHostname()},
							  &power_down);
		// Wi-Fi setup from the phone (wifi.connect, wifi.status): NetworkManager
		// through nmcli on its own thread. Without NetworkManager, wifi.status
		// says unavailable and a join fails with the reason. Stopped before the
		// phone link, so no result comes after it.
		dlidar::network::NmcliWifi wifi(std::make_unique<dlidar::network::ProcessRunner>(), {});
		wifi.Start();
		dlidar::WifiSetup wifi_setup(wifi);
		// If the block unwinds, the join stops before wifi_setup goes, so no
		// late result reaches it.
		struct StopWifi
		{
			dlidar::network::NmcliWifi &wifi;
			~StopWifi() { wifi.Stop(); }
		} stop_wifi{wifi};
		// The service's log for log.get (openspec phone-link-logs): the journal,
		// read on the phone loop's thread.
		dlidar::journal::JournalReader log_reader({});
		// The recordings for scans.list / scans.rename / scans.delete (openspec
		// phone-scans): the folders in OutputDirectory(), the one being
		// recorded or saved refused.
		dlidar::FileScanStore scan_store(OutputDirectory());
		dlidar::Scans scans(controller, scan_store);
		dlidar::phone::BleOptions ble;
		ble.enabled = settings.phone.ble;
		ble.name = settings.phone.name;
		if (led) // the LED flashes twice a second while the pairing window is open
			ble.on_pairing = [led](bool open) { led->SetPairing(open); };
		std::string why;
		std::unique_ptr<dlidar::phone::PhoneLink> phone =
			dlidar::phone::PhoneLink::Start(api, dlidar::phone::SocketDirectory(), ble, why, &wifi_setup, &log_reader,
											&scans);
		if (!why.empty())
			std::cerr << "WARNING: no phone socket (" << why << ")" << std::endl;
		if (phone)
			hub.AddAsync(phone->Events());
		// SIGUSR1 (tools/pair.sh): the pairing window; SIGUSR2 (tools/pair.sh
		// --forget): forget every phone, then the window. While dLidar waits.
		auto pairing = [&] {
			bool forget = ForgetRequested().exchange(false);
			if (PairingRequested().exchange(false) || forget)
			{
				if (phone)
					phone->OpenPairingWindow(forget);
				else
					std::cerr << "WARNING: no pairing window: the phone link is not running" << std::endl;
			}
		};
		if (once)
		{
			controller.StartRecording();
			for (dlidar::DeviceState s = controller.Status().state;
				 s != dlidar::DeviceState::Idle && s != dlidar::DeviceState::Error; s = controller.Status().state)
			{
				pairing();
				std::this_thread::sleep_for(std::chrono::milliseconds(100));
			}
			controller.WaitIdle();
		}
		else
		{
			ButtonCommands commands(controller, PowerOff);
			dlidar::gpio::ButtonInput button(
				std::move(button_line), [&] { commands.OnShort(); }, [&] { commands.OnLong(); });
			// The pairing button: short = the pairing window, 5 s = forget every
			// phone first (PhoneLink::OpenPairingWindow).
			PairingButtonCommands pairing_commands(
				phone ? std::function<void(bool)>([&](bool forget) { phone->OpenPairingWindow(forget); }) : nullptr);
			std::unique_ptr<dlidar::gpio::ButtonInput> pairing_button;
			if (pairing_line)
				pairing_button = std::make_unique<dlidar::gpio::ButtonInput>(
					std::move(pairing_line), [&] { pairing_commands.OnShort(); },
					[&] { pairing_commands.OnLong(); });
			std::cout << "Ready: press the button (GPIO " << settings.gpio.button_gpio
					  << ") to start a recording, again to save it; hold it 5 s to power down." << std::endl;
			if (pairing_button)
				std::cout << "The pairing button (GPIO " << settings.gpio.pairing_button_gpio
						  << ") opens the Bluetooth pairing window; hold it 5 s to forget every phone first." << std::endl;
			while (!StopRequested())
			{
				pairing();
				std::this_thread::sleep_for(std::chrono::milliseconds(100));
			}
			controller.StopRecording();
			controller.WaitIdle();
		}
		// A running Wi-Fi join is abandoned (its unsaved profile removed). The
		// final state reaches the clients (up to 200 ms), then the socket
		// goes; before the controller the API points to.
		wifi.Stop();
		if (phone)
			phone->Shutdown();
	}

	sensor->Stop();

	return 0;
}
