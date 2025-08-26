#include "gpio_manager.hpp"

GpioManager::GpioManager(GPIO_TypeDef* gpio_port, uint16_t gpio_pin, bool reverse)
    : gpio_port_(gpio_port), gpio_pin_(gpio_pin), reverse_(reverse) {}

void GpioManager::Write(GPIO_PinState pin_state) const {
    HAL_GPIO_WritePin(gpio_port_, gpio_pin_, pin_state);
}

void GpioManager::Toggle() const{
    HAL_GPIO_TogglePin(gpio_port_, gpio_pin_);
}

void GpioManager::On() const {
    if (reverse_) {
        HAL_GPIO_WritePin(gpio_port_, gpio_pin_, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(gpio_port_, gpio_pin_, GPIO_PIN_RESET);
    }
}

void GpioManager::Off() const {
    if (reverse_) {
        HAL_GPIO_WritePin(gpio_port_, gpio_pin_, GPIO_PIN_RESET);
    } else {
        HAL_GPIO_WritePin(gpio_port_, gpio_pin_, GPIO_PIN_SET);
    }
}

bool GpioManager::Read() const {
    if (reverse_) {
        return (HAL_GPIO_ReadPin(gpio_port_, gpio_pin_) == GPIO_PIN_SET);
    }
    return (HAL_GPIO_ReadPin(gpio_port_, gpio_pin_));
}

bool GpioManager::isPushed() const {
    if (reverse_) {
        return (HAL_GPIO_ReadPin(gpio_port_, gpio_pin_) == GPIO_PIN_SET);
    }
    return (HAL_GPIO_ReadPin(gpio_port_, gpio_pin_) == GPIO_PIN_RESET);
}

bool GpioManager::isSense() const {
    if (reverse_) {
        return (HAL_GPIO_ReadPin(gpio_port_, gpio_pin_) == GPIO_PIN_RESET);
    }
    
    return (HAL_GPIO_ReadPin(gpio_port_, gpio_pin_) == GPIO_PIN_SET);
}