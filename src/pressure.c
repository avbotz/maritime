/*This code is supposed to average 20 samples by taking a sample every ms and each time
 * pressure_get_depth_m is called(every 20ms), it takes the average of the 20 samples. After it is
 * called everything is reset so 20 new samples are collected
 */

#include "pressure.h"

#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/logging/log.h>
#include <zephyr/kernel.h>

#include <stdbool.h>

LOG_MODULE_REGISTER(pressure, LOG_LEVEL_DBG);

static const struct adc_dt_spec adc_channel = ADC_DT_SPEC_GET_BY_IDX(DT_PATH(zephyr_user), 0);

static int16_t sample_buf;
/* the value of the ADC reading goes to sample_buf and is accesible there */
static struct adc_sequence sequence = {
	.buffer = &sample_buf,
	.buffer_size = sizeof(sample_buf),
};

/* Raw ADC reading at the surface. Taken at startup and at each kill switch release */
static int initial_sample;
static bool have_initial_sample;

/* 20 readings, each one is taken each ms */
#define PRESSURE_SAMPLES 20

K_MUTEX_DEFINE(pressure_lock);

/*Sum so far and how many have been added*/
static int sample_sum;
static int sample_count;

/* ADC counts per metre of water, from a linear fit of readings against measured depth */
#define COUNTS_PER_METER 365.0f

int pressure_init(void)
{
	if (!adc_is_ready_dt(&adc_channel)) {
		LOG_ERR("ADC controller %s not ready", adc_channel.dev->name);
		return -ENODEV;
	}

	int ret = adc_channel_setup_dt(&adc_channel);

	if (ret != 0) {
		LOG_ERR("Failed to setup ADC channel: %d", ret);
		return ret;
	}

	ret = adc_sequence_init_dt(&adc_channel, &sequence);

	if (ret != 0) {
		LOG_ERR("Failed to init ADC sequence: %d", ret);
		return ret;
	}

	return pressure_reset_reference();
}

static int pressure_get_raw(void)
{
	int ret = adc_read_dt(&adc_channel, &sequence);

	if (ret != 0) {
		LOG_ERR("Failed to read ADC: %d", ret);
		return ret;
	}

	return sample_buf;
}
/*This loop now runs only to get the initial value*/
static int get_raw_averaged_pressure(void)
{
	int sum = 0;
	int good = 0;
	int pressure_max_reads = 30;
	int sample_number = 10;

	for (int i = 0; i < pressure_max_reads && good < sample_number; i++) {
		int raw = pressure_get_raw();

		if (raw > 0) {
			sum += raw;
			good++;
		}
	}

	return good == sample_number ? sum / good : -EIO;
}

static float raw_to_depth(int raw)
{
	return (float)(raw - initial_sample) / COUNTS_PER_METER;
}

int pressure_reset_reference(void)
{
	int sample = get_raw_averaged_pressure();

	if (sample < 0) {
		return sample;
	}

	initial_sample = sample;
	have_initial_sample = true;

	LOG_DBG("Surface pressure: %d", initial_sample);

	return 0;
}

/* Thread to take sample every ms */
#define PRESSURE_STACK_SIZE 1024
#define PRESSURE_PRIORITY   5

static void pressure_sample_thread(void *p1, void *p2, void *p3)
{
	/*Dont use arguments*/
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);
	int64_t next_sample_ms = k_uptime_get();

	while (true) {
		next_sample_ms += 1;

		if (have_initial_sample) {
			int raw = pressure_get_raw();

			if (raw > 0) {
				k_mutex_lock(&pressure_lock, K_FOREVER);
				if (sample_count < PRESSURE_SAMPLES) {
					sample_sum += raw;
					sample_count += 1;
				}
				k_mutex_unlock(&pressure_lock);
			}
		}
		/*Checks if reading is ahead or behind. If still ahead, then it sleeps until next ms
		 * otherwise the next_sample_ms=current time
		 */
		int64_t now_ms = k_uptime_get();

		if (next_sample_ms > now_ms) {
			k_sleep(K_MSEC((int32_t)(next_sample_ms - now_ms)));
		} else {
			next_sample_ms = now_ms;
		}
	}
}
/*Creates and starts thread*/
K_THREAD_DEFINE(pressure_tid, PRESSURE_STACK_SIZE, pressure_sample_thread, NULL, NULL, NULL,
		PRESSURE_PRIORITY, 0, 0);

int pressure_get_depth_m(float *depth_m)
{
	if (!have_initial_sample || depth_m == NULL) {
		return -EIO;
	}

	int sum_copy = 0;
	int count_copy = 0;

	k_mutex_lock(&pressure_lock, K_FOREVER);
	sum_copy = sample_sum;
	count_copy = sample_count;
	sample_sum = 0;
	sample_count = 0;
	k_mutex_unlock(&pressure_lock);

	if (count_copy <= 0) {
		return -EAGAIN;
	}

	int avg_raw = sum_copy / count_copy;
	*depth_m = raw_to_depth(avg_raw);
	return 0;
}
