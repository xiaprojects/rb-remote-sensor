/* MIT license, Copyright (c) 2025 The_MiNuS: see ms4525do_rb.h and LICENSE.ms4525do_rb */
#include "ms4525do_rb.h"

#include <math.h>
#include <string.h>

/* --- Sensor specifics --- */
#define MS4525_COUNTS_MAX 16383.0f
#define MS4525_DEFAULT_ADDR 0x28

/* 1 PSI in Pa */
#define PSI_TO_PA 6894.757293168f

/* Transfer function typical spans:
 *  - Output Type A: 10%..90% of counts
 *  - Output Type B: 5%..95% of counts
 */
static inline float output_min_counts(bool type_b) { return (type_b ? 0.05f : 0.10f) * MS4525_COUNTS_MAX; }
static inline float output_max_counts(bool type_b) { return (type_b ? 0.95f : 0.90f) * MS4525_COUNTS_MAX; }
static inline float output_span_counts(bool type_b) { return output_max_counts(type_b) - output_min_counts(type_b); }

static void ms4525_decode(const uint8_t buf[4], uint16_t *pressure_counts, uint16_t *temp_counts,
                          ms4525_status_t *status)
{
  *status = (ms4525_status_t)((buf[0] >> 6) & 0x03);
  *pressure_counts = (uint16_t)((uint16_t)(buf[0] & 0x3F) << 8 | buf[1]);
  *temp_counts = (uint16_t)((uint16_t)buf[2] << 3 | buf[3] >> 5);
}

static float pressure_counts_to_pa(const ms4525do_rb_t *dev, uint16_t counts)
{
  const float cmin = output_min_counts(dev->output_type_b);
  const float span = output_span_counts(dev->output_type_b);

  float c = (float)counts;
  if (c < cmin) c = cmin;
  if (c > (cmin + span)) c = cmin + span;

  float ratio = (c - cmin) / span; /* 0..1 */
  return dev->p_min_pa + ratio * (dev->p_max_pa - dev->p_min_pa);
}

static float airspeed_ms_from_dp(float dp_pa, float rho_air_kgm3)
{
  if (rho_air_kgm3 <= 0.0f) rho_air_kgm3 = 1.225f;
  float q = fabsf(dp_pa);
  return sqrtf((2.0f * q) / rho_air_kgm3);
}

float ms4525do_rb_low_cut_pa(float dp_pa)
{
  float q = fabsf(dp_pa);
  if (q <= MS4525_LOW_CUT_PA) return 0.0f;
  if (q < 2.0f * MS4525_LOW_CUT_PA) return 2.0f * (q - MS4525_LOW_CUT_PA);
  return q;
}

float ms4525do_rb_filter_alpha(uint8_t level)
{
  if (level > MS4525_FILTER_MAX) level = MS4525_FILTER_MAX;
  return 1.0f / (level + 1.0f);
}

void ms4525do_rb_init_1psi(ms4525do_rb_t *dev, uint8_t addr_7bit, float filter_alpha, bool output_type_b)
{
  if (!dev) return;
  memset(dev, 0, sizeof(*dev));

  dev->addr_7bit = (addr_7bit == 0) ? MS4525_DEFAULT_ADDR : addr_7bit;

  /* Assumption: +/-1 PSI differential */
  dev->p_min_pa = -PSI_TO_PA;
  dev->p_max_pa = +PSI_TO_PA;

  dev->output_type_b = output_type_b;

  if (filter_alpha < 0.0f) filter_alpha = 0.0f;
  if (filter_alpha > 1.0f) filter_alpha = 1.0f;
  dev->filter_alpha = filter_alpha;

  dev->dp_filtered_pa = 0.0f;
  dev->last_status = MS4525_STATUS_RESERVED;
}

bool ms4525do_rb_frame_plausible(const ms4525do_rb_t *dev, const uint8_t frame[4])
{
  if (!dev || !frame) return false;
  uint16_t pc = 0, tc = 0;
  ms4525_status_t st = MS4525_STATUS_RESERVED;
  ms4525_decode(frame, &pc, &tc, &st);
  /* Status 2 is a sensor fault, 3 never appears in normal operation */
  if (st == MS4525_STATUS_FAULT || st == MS4525_STATUS_RESERVED) return false;
  /* A floating or shorted bus reads all ones or all zeros */
  if (pc == 0 || pc == 0x3FFF || tc == 0 || tc == 0x7FF) return false;
  return true;
}

void ms4525do_rb_rezero(ms4525do_rb_t *dev)
{
  if (!dev) return;
  dev->zero_sum_pa = 0.0f;
  dev->zero_samples = 0;
  dev->zeroed = false;
  dev->zero_rejected = false;
}

int ms4525do_rb_frame_pa(const ms4525do_rb_t *dev, const uint8_t frame[4], float *dp_pa)
{
  if (!ms4525do_rb_frame_plausible(dev, frame)) return RB_MAG_ERR_BUS;
  uint16_t pc = 0, tc = 0;
  ms4525_status_t st = MS4525_STATUS_RESERVED;
  ms4525_decode(frame, &pc, &tc, &st);
  if (st == MS4525_STATUS_STALE) return RB_MAG_NO_DATA;
  *dp_pa = pressure_counts_to_pa(dev, pc);
  return RB_MAG_OK;
}

int ms4525do_rb_update_pa(ms4525do_rb_t *dev, float dp_pa, float rho_air_kgm3)
{
  if (!dev->zeroed) {
    dev->zero_sum_pa += dp_pa;
    dev->zero_samples++;
    if (dev->zero_samples < MS4525_ZERO_SAMPLES) return RB_MAG_NO_DATA;
    float mean = dev->zero_sum_pa / (float)dev->zero_samples;
    if (fabsf(mean) <= MS4525_ZERO_MAX_PA) {
      dev->zero_offset_pa = mean;
    } else {
      /* Moving air: keep the offset in use (0 at power-on) */
      dev->zero_rejected = true;
    }
    dev->zeroed = true;
    /* The filter starts on the first corrected reading, not on 0 */
    dev->dp_filtered_pa = dp_pa - dev->zero_offset_pa;
  }

  dp_pa -= dev->zero_offset_pa;
  dev->last_dp_pa = dp_pa;

  /* Filter dp */
  if (dev->filter_alpha >= 1.0f) {
    dev->dp_filtered_pa = dp_pa;
  } else {
    dev->dp_filtered_pa = dev->dp_filtered_pa + dev->filter_alpha * (dp_pa - dev->dp_filtered_pa);
  }

  float v_ms = airspeed_ms_from_dp(ms4525do_rb_low_cut_pa(dev->dp_filtered_pa), rho_air_kgm3);
  dev->last_v_ms = v_ms;
  dev->last_v_kmh = v_ms * 3.6f;

  return RB_MAG_OK;
}

float ms4525do_rb_air_density_kgm3(float p_pa, float temp_c)
{
  const float R = 287.05f; /* J/(kg*K) */
  float T = temp_c + 273.15f;
  if (T <= 0.0f) T = 273.15f;
  if (p_pa <= 0.0f) p_pa = 101325.0f;
  return p_pa / (R * T);
}
