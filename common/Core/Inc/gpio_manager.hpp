#ifndef LED_MANAGER_HPP_
#define LED_MANAGER_HPP_

#include "gpio.h"

class GpioManager {
    public:
        explicit GpioManager(GPIO_TypeDef* gpio_port, uint16_t gpio_pin, bool reverse = false);
        void Write(GPIO_PinState pin_state) const;
        void Toggle() const;
        void On() const;
        void Off() const;
        bool Read() const;
        bool isPushed() const;
        bool isSense() const;
    private:
        GPIO_TypeDef* gpio_port_;
        uint16_t gpio_pin_;
        bool reverse_;
};

#endif  // LED_MANAGER_HPP_