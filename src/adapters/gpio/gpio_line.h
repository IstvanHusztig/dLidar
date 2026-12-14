#pragma once

#include "adapters/gpio/gpio_lines.h"

#include <memory>
#include <string>

namespace dlidar::gpio
{
    // One GPIO line of the Pi's 40-pin header through the kernel's GPIO
    // character device (uAPI v2, <linux/gpio.h>); the only code that sees
    // it. The header's lines are on the chip labelled pinctrl-rp1 (Pi 5) or
    // pinctrl-bcm2835 (Pi 4); its /dev/gpiochipN number depends on the kernel.
    class GpioLine : public ButtonLine
    {
    public:
        // A button to GND: input with the internal pull-up, both edges,
        // 50 ms kernel debounce where supported; low = pressed. nullptr with
        // the reason in `error`.
        static std::unique_ptr<GpioLine> OpenButton(int line, std::string &error);
        ~GpioLine() override;

        bool Wait(int timeout_ms, std::vector<ButtonChange> &out) override;

    private:
        explicit GpioLine(int fd) : fd_(fd) {}
        int fd_;
    };
}
