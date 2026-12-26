## REMOVED Requirements

### Requirement: LED wiring
**Reason**: The device has no LED (user decision, 2026-12-14).
**Migration**: None; the phone shows the device state.

### Requirement: Recording shown by a steady light
**Reason**: No LED.
**Migration**: The phone's `state` event.

### Requirement: Saving shown by blinking
**Reason**: No LED.
**Migration**: The phone's `state` event (`finalizing`).

### Requirement: Failure shown by fast flashes
**Reason**: No LED.
**Migration**: The phone's `state` (`error`) and `warning` events.

### Requirement: The LED never affects a recording
**Reason**: No LED.
**Migration**: None.
