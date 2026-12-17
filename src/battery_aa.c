/* SPDX-License-Identifier: MIT
 * AA battery gauge: ADC reading, then linear interpolation over the devicetree curve.
 */
#define DT_DRV_COMPAT kbdmod_battery_aa

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

static const struct device *const adc = DEVICE_DT_GET(DT_IO_CHANNELS_CTLR(DT_DRV_INST(0)));
static const int32_t curve[] = DT_INST_PROP(0, curve);

BUILD_ASSERT(ARRAY_SIZE(curve) >= 4 && ARRAY_SIZE(curve) % 2 == 0,
             "curve needs at least two mV/percent pairs");

static const struct adc_channel_cfg channel_cfg = {
    .gain = ADC_GAIN_1_6,
    .reference = ADC_REF_INTERNAL,
    .acquisition_time = ADC_ACQ_TIME(ADC_ACQ_TIME_MICROSECONDS, 40),
    .input_positive = SAADC_CH_PSELP_PSELP_AnalogInput0 + DT_IO_CHANNELS_INPUT(DT_DRV_INST(0)),
};

static int16_t adc_raw;
static struct adc_sequence sequence = {
    .channels = BIT(0),
    .buffer = &adc_raw,
    .buffer_size = sizeof(adc_raw),
    .oversampling = 4,
    .resolution = 12,
    .calibrate = true,
};

static int32_t millivolts;
static int32_t percent;

static int32_t mv_to_percent(int32_t mv) {
    const int last = ARRAY_SIZE(curve) - 2;

    if (mv >= curve[0]) {
        return curve[1];
    }
    for (int i = 2; i <= last; i += 2) {
        if (mv >= curve[i]) {
            return curve[i + 1] + (mv - curve[i]) * (curve[i - 1] - curve[i + 1]) /
                                      (curve[i - 2] - curve[i]);
        }
    }
    return curve[last + 1];
}

static int battery_aa_fetch(const struct device *dev, enum sensor_channel chan) {
    if (chan != SENSOR_CHAN_ALL && chan != SENSOR_CHAN_GAUGE_VOLTAGE &&
        chan != SENSOR_CHAN_GAUGE_STATE_OF_CHARGE) {
        return -ENOTSUP;
    }

    int err = adc_read(adc, &sequence);
    sequence.calibrate = false;
    if (err) {
        return err;
    }

    int32_t mv = MAX(adc_raw, 0);
    adc_raw_to_millivolts(adc_ref_internal(adc), channel_cfg.gain, sequence.resolution, &mv);
    millivolts = (int64_t)mv * DT_INST_PROP(0, full_ohms) / DT_INST_PROP(0, output_ohms);
    percent = mv_to_percent(millivolts);
    LOG_DBG("AA battery %d mV, %d%%", millivolts, percent);
    return 0;
}

static int battery_aa_get(const struct device *dev, enum sensor_channel chan,
                          struct sensor_value *val) {
    switch (chan) {
    case SENSOR_CHAN_GAUGE_VOLTAGE:
        val->val1 = millivolts / 1000;
        val->val2 = (millivolts % 1000) * 1000;
        return 0;
    case SENSOR_CHAN_GAUGE_STATE_OF_CHARGE:
        val->val1 = percent;
        val->val2 = 0;
        return 0;
    default:
        return -ENOTSUP;
    }
}

static int battery_aa_init(const struct device *dev) {
    if (!device_is_ready(adc)) {
        return -ENODEV;
    }
    return adc_channel_setup(adc, &channel_cfg);
}

static const struct sensor_driver_api battery_aa_api = {
    .sample_fetch = battery_aa_fetch,
    .channel_get = battery_aa_get,
};

DEVICE_DT_INST_DEFINE(0, battery_aa_init, NULL, NULL, NULL, POST_KERNEL,
                      CONFIG_SENSOR_INIT_PRIORITY, &battery_aa_api);
