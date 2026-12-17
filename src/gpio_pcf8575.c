/* SPDX-License-Identifier: MIT
 *
 * PCF8575 output driver for ZMK v0.3 (Zephyr 3.5), which only ships the 8-bit PCF8574.
 * ZMK's matrix scanner changes outputs from an interrupt handler, where I2C is not
 * allowed. Those changes are stored and sent from the system work queue, ahead of the scan.
 */
#define DT_DRV_COMPAT kbdmod_pcf8575

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/gpio/gpio_utils.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define I2C_TRIES 3

struct pcf8575_config {
    struct gpio_driver_config common; /* must be first */
    struct i2c_dt_spec i2c;
};

struct pcf8575_data {
    struct gpio_driver_data common; /* must be first */
    const struct device *dev;
    struct k_spinlock state_lock;
    struct k_mutex bus_lock;
    struct k_work flush_work;
    uint16_t out; /* 1 = released high (also input), 0 = driven low */
};

static int pcf8575_flush(const struct device *dev) {
    const struct pcf8575_config *cfg = dev->config;
    struct pcf8575_data *data = dev->data;
    int err = 0;

    k_mutex_lock(&data->bus_lock, K_FOREVER);
    for (int i = 0; i < I2C_TRIES; i++) {
        uint8_t buf[2];
        k_spinlock_key_t key = k_spin_lock(&data->state_lock);
        sys_put_le16(data->out, buf);
        k_spin_unlock(&data->state_lock, key);

        err = i2c_write_dt(&cfg->i2c, buf, sizeof(buf));
        if (err == 0) {
            break;
        }
    }
    k_mutex_unlock(&data->bus_lock);

    if (err) {
        LOG_ERR("PCF8575 write failed: %d", err);
    }
    return err;
}

static void pcf8575_flush_work(struct k_work *work) {
    struct pcf8575_data *data = CONTAINER_OF(work, struct pcf8575_data, flush_work);
    pcf8575_flush(data->dev);
}

static int pcf8575_update(const struct device *dev, uint16_t mask, uint16_t value,
                          uint16_t toggle) {
    struct pcf8575_data *data = dev->data;
    k_spinlock_key_t key = k_spin_lock(&data->state_lock);
    data->out = ((data->out & ~mask) | (value & mask)) ^ toggle;
    k_spin_unlock(&data->state_lock, key);

    if (k_is_in_isr()) {
        k_work_submit(&data->flush_work);
        return 0;
    }
    return pcf8575_flush(dev);
}

static int pcf8575_pin_configure(const struct device *dev, gpio_pin_t pin, gpio_flags_t flags) {
    if (flags & (GPIO_PULL_UP | GPIO_PULL_DOWN | GPIO_SINGLE_ENDED)) {
        return -ENOTSUP;
    }
    /* Inputs and disconnected pins are released high. */
    bool low = (flags & GPIO_OUTPUT) && (flags & GPIO_OUTPUT_INIT_LOW);
    return pcf8575_update(dev, BIT(pin), low ? 0 : BIT(pin), 0);
}

static int pcf8575_port_get_raw(const struct device *dev, gpio_port_value_t *value) {
    const struct pcf8575_config *cfg = dev->config;
    struct pcf8575_data *data = dev->data;
    uint8_t buf[2];

    if (k_is_in_isr()) {
        return -EWOULDBLOCK;
    }
    k_mutex_lock(&data->bus_lock, K_FOREVER);
    int err = i2c_read_dt(&cfg->i2c, buf, sizeof(buf));
    k_mutex_unlock(&data->bus_lock);
    if (err == 0) {
        *value = sys_get_le16(buf);
    }
    return err;
}

static int pcf8575_port_set_masked_raw(const struct device *dev, gpio_port_pins_t mask,
                                       gpio_port_value_t value) {
    return pcf8575_update(dev, mask, value, 0);
}

static int pcf8575_port_set_bits_raw(const struct device *dev, gpio_port_pins_t pins) {
    return pcf8575_update(dev, pins, pins, 0);
}

static int pcf8575_port_clear_bits_raw(const struct device *dev, gpio_port_pins_t pins) {
    return pcf8575_update(dev, pins, 0, 0);
}

static int pcf8575_port_toggle_bits(const struct device *dev, gpio_port_pins_t pins) {
    return pcf8575_update(dev, 0, 0, pins);
}

static int pcf8575_pin_interrupt_configure(const struct device *dev, gpio_pin_t pin,
                                           enum gpio_int_mode mode, enum gpio_int_trig trig) {
    return mode == GPIO_INT_MODE_DISABLED ? 0 : -ENOTSUP;
}

static int pcf8575_init(const struct device *dev) {
    const struct pcf8575_config *cfg = dev->config;
    struct pcf8575_data *data = dev->data;

    data->dev = dev;
    data->out = 0xFFFF; /* power-on state of the chip */
    k_mutex_init(&data->bus_lock);
    k_work_init(&data->flush_work, pcf8575_flush_work);

    return device_is_ready(cfg->i2c.bus) ? 0 : -ENODEV;
}

static const struct gpio_driver_api pcf8575_api = {
    .pin_configure = pcf8575_pin_configure,
    .port_get_raw = pcf8575_port_get_raw,
    .port_set_masked_raw = pcf8575_port_set_masked_raw,
    .port_set_bits_raw = pcf8575_port_set_bits_raw,
    .port_clear_bits_raw = pcf8575_port_clear_bits_raw,
    .port_toggle_bits = pcf8575_port_toggle_bits,
    .pin_interrupt_configure = pcf8575_pin_interrupt_configure,
};

#define PCF8575_INST(n)                                                                            \
    static const struct pcf8575_config pcf8575_config_##n = {                                      \
        .common = {.port_pin_mask = GPIO_PORT_PIN_MASK_FROM_DT_INST(n)},                           \
        .i2c = I2C_DT_SPEC_INST_GET(n),                                                            \
    };                                                                                             \
    static struct pcf8575_data pcf8575_data_##n;                                                   \
    DEVICE_DT_INST_DEFINE(n, pcf8575_init, NULL, &pcf8575_data_##n, &pcf8575_config_##n,           \
                          POST_KERNEL, 70, &pcf8575_api);

DT_INST_FOREACH_STATUS_OKAY(PCF8575_INST)
