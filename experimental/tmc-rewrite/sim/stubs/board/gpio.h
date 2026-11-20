#ifndef GPIO_H
#define GPIO_H
#include <stdint.h>
struct gpio_in { uint32_t pin; };
struct gpio_out { uint32_t pin; };
struct gpio_in gpio_in_setup(uint32_t pin, int32_t pull_up);
uint8_t gpio_in_read(struct gpio_in g);
struct gpio_out gpio_out_setup(uint32_t pin, uint8_t val);
void gpio_out_write(struct gpio_out g, uint8_t val);
#endif
