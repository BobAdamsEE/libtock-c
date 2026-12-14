// Internal monitor check for Chameleon: BATT_PROT_MON, IGN_MON, BOARD_TEMP,
// 5V_MON and 3V3_MON through the kernel's ADC driver (AFEC0/AFEC1).
//
// Every second it averages 16 samples per channel and prints the 12-bit code,
// the pin voltage and the value at the source, using nominal component values
// and VREFP = 3.3 V. Each value is checked against the worst-case band from
// 11-20_Design/12_ElectricalDesign/11_CircuitBoards/PCB-0001/00_Analysis/
// monitor_scaling.py (tools/monitor_model.py); the bands are copied below.
//
// To check the absolute readings properly, compare them with a DMM at the
// test points named below. Measuring +3V3 tightens the bands (see the model).

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include <libtock-sync/peripherals/adc.h>
#include <libtock-sync/services/alarm.h>

#define SAMPLES 16
#define FULL_SCALE 4096.0f
#define VREF_V 3.3f

// Userspace channel order, from boards/chameleon/src/main.rs.
enum { CH_BATT = 0, CH_IGN = 1, CH_TEMP = 2, CH_5V = 3, CH_3V3 = 4, NUM_CH = 5 };

// Divider ratios (bottom / (top + bottom)), nominal.
#define K_BATT (2400.0f / 12400.0f)  // R55 10k, R56 2.4k
#define K_IGN (2400.0f / 12400.0f)   // R60 10k, R61 2.4k
#define K_5V 0.5f                    // R57, R58 10k
#define K_3V3 0.5f                   // R62, R63 10k
// BOARD_TEMP: R59 10k from +3V3, RT1 NTC 10k at 25 C to GND.
#define R59_OHM 10000.0f
#define NTC_R25_OHM 10000.0f
#define NTC_B_K 3435.0f  // ASSUMPTION: not yet checked against the TDK datasheet

// Worst-case bands from monitor_model.py (1 % parts, AFE gain/offset/INL,
// +3V3 within its +/-4 % supervisor window).
#define CODE_3V3_MIN 1967
#define CODE_3V3_MAX 2145
#define V5_MIN 4.635f  // reading for a true 5.000 V
#define V5_MAX 5.418f
// BATT_PROT and IGN: plausibility only, since the supply is whatever the bench
// is set to: 6-17 V when on, and IGN reads ~0 when off.
#define VBATT_MIN 6.0f
#define VBATT_MAX 17.05f
// BOARD_TEMP: plausible bench temperatures.
#define T_MIN_C 5.0f
#define T_MAX_C 50.0f

static uint32_t resolution = 12;

static int sample_avg(uint8_t ch, float* code) {
  uint32_t sum = 0;
  for (int i = 0; i < SAMPLES; i++) {
    uint16_t s = 0;
    returncode_t rc = libtocksync_adc_sample(ch, &s);
    if (rc != RETURNCODE_SUCCESS) return rc;
    sum += s >> (16 - resolution);  // the HIL left-justifies samples
  }
  *code = (float)sum / SAMPLES;
  return RETURNCODE_SUCCESS;
}

// Prints value*1000 as a signed fixed-point number with 3 decimals.
static void print_milli(const char* label, float value, const char* unit) {
  int32_t m = (int32_t)lroundf(value * 1000.0f);
  const char* sign = m < 0 ? "-" : "";
  if (m < 0) m = -m;
  printf("%s %s%ld.%03ld %s", label, sign, (long)(m / 1000), (long)(m % 1000), unit);
}

static float ntc_temp_c(float code) {
  float x = code / FULL_SCALE;
  if (x <= 0.0f || x >= 1.0f) return NAN;
  float r = R59_OHM * x / (1.0f - x);
  return 1.0f / (1.0f / 298.15f + logf(r / NTC_R25_OHM) / NTC_B_K) - 273.15f;
}

int main(void) {
  libtocksync_alarm_delay_ms(500);
  printf("\r\nmonitors 1.0\r\n");
  if (!libtocksync_adc_exists()) {
    printf("no ADC driver\r\n@@MON FAIL driver\r\n");
    return 0;
  }
  int count = 0;
  uint32_t ref_mv = 0;
  libtocksync_adc_channel_count(&count);
  libtocksync_adc_resolution_bits(&resolution);
  libtocksync_adc_reference_voltage(&ref_mv);
  printf("%d channels, %lu bits, reference %lu mV\r\n", count, (unsigned long)resolution, (unsigned long)ref_mv);
  if (count < NUM_CH) {
    printf("@@MON FAIL channel-count\r\n");
    return 0;
  }

  for (uint32_t pass = 1;; pass++) {
    float c[NUM_CH];
    bool ok = true;
    for (int ch = 0; ch < NUM_CH; ch++) {
      int rc = sample_avg((uint8_t)ch, &c[ch]);
      if (rc != RETURNCODE_SUCCESS) {
        printf("ch %d: %s\r\n", ch, tock_strrcode(rc));
        ok = false;
        c[ch] = NAN;
      }
    }
    float pin[NUM_CH];
    for (int ch = 0; ch < NUM_CH; ch++) pin[ch] = c[ch] / FULL_SCALE * VREF_V;

    float vbatt = pin[CH_BATT] / K_BATT, vign = pin[CH_IGN] / K_IGN, v5 = pin[CH_5V] / K_5V;
    float v33 = pin[CH_3V3] / K_3V3;  // ratiometric: always ~3.3 V, see main.c header
    float t = ntc_temp_c(c[CH_TEMP]);

    bool batt_ok = vbatt >= VBATT_MIN && vbatt <= VBATT_MAX;
    bool ign_ok = vign <= VBATT_MAX;  // on or off are both fine
    bool t_ok = t >= T_MIN_C && t <= T_MAX_C;
    bool v5_ok = v5 >= V5_MIN && v5 <= V5_MAX;
    bool v33_ok = c[CH_3V3] >= CODE_3V3_MIN && c[CH_3V3] <= CODE_3V3_MAX;

    printf("--- pass %lu\r\n", (unsigned long)pass);
    const char* names[NUM_CH] = {"BATT_PROT_MON", "IGN_MON      ", "BOARD_TEMP   ", "5V_MON       ",
                                 "3V3_MON      "};
    float val[NUM_CH] = {vbatt, vign, t, v5, v33};
    const char* unit[NUM_CH] = {"V", "V", "C", "V", "V (ratiometric)"};
    bool good[NUM_CH] = {batt_ok, ign_ok, t_ok, v5_ok, v33_ok};
    for (int ch = 0; ch < NUM_CH; ch++) {
      int32_t code10 = (int32_t)lroundf(c[ch] * 10.0f);
      printf("%s code %4ld.%ld ", names[ch], (long)(code10 / 10), (long)(code10 % 10));
      print_milli(" pin", pin[ch], "V ");
      print_milli(" ->", val[ch], unit[ch]);
      printf("  %s\r\n", good[ch] ? "ok" : "OUT OF BAND");
      ok = ok && good[ch];
    }
    printf("@@MON %s\r\n", ok ? "PASS" : "FAIL");
    libtocksync_alarm_delay_ms(1000);
  }
}
