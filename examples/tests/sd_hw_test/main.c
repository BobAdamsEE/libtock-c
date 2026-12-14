// SD card test executor for Chameleon, driven by a host over SWD.
//
// The host writes a command into `mb` (address printed at start-up), then
// increments mb.seq. The app runs it, fills in status and results, prints a
// line to the console (RTT), and sets mb.done = mb.seq. Host side:
// 11-20_Design/14_SoftwareDesign/tools/sd_hw_test.py.
//
// Needs a kernel built with the sd_write feature. Every write, erase and
// raw command goes to whatever LBA the host names: the app checks only that
// it is on the card.
//
// Data patterns are a function of (LBA, word, seed), so any range can be
// verified without keeping a copy.

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <libtock-sync/services/alarm.h>
#include <libtock/peripherals/syscalls/alarm_syscalls.h>

#include "sdmmc.h"

#define CHUNK_MAX 64
#define BUF_BYTES (CHUNK_MAX * SDMMC_BLOCK_SIZE)

enum {
  CMD_PING = 0,
  CMD_INIT = 1,          // -> r0 blocks, r1 clock Hz, r2 width, r3 flags
  CMD_SET_BUS = 2,       // a0 width, a1 Hz (<= 25 MHz, card and host)
  CMD_HIGH_SPEED = 3,    // a0 Hz (host clock after the switch); CMD6 mode 1, group 1 = 1
  CMD_WRITE = 4,         // a0 lba, a1 count, a2 seed, a3 blocks per write -> r0 ms
  CMD_VERIFY = 5,        // a0 lba, a1 count, a2 seed -> r0 bad bytes, r1 first bad LBA, r2 ms
  CMD_ERASE = 6,         // a0 first, a1 last, a2 CMD38 argument -> r0 ms, r1 R1
  CMD_VERIFY_FILL = 7,   // a0 lba, a1 count, a2 byte -> r0 bad bytes, r1 first bad LBA, r2 ms
  CMD_READ = 8,          // a0 lba, a1 count, a2 blocks per read -> r0 ms
  CMD_SWITCH_STATUS = 9, // CMD6 mode 0 -> r0..r3 status bytes 0-15 (MSB first)
  CMD_CARD_STATUS = 10,  // CMD13 -> r0 R1
};

typedef struct {
  uint32_t magic;  // MB_MAGIC once the app is ready
  uint32_t seq;    // host increments to run a command
  uint32_t done;   // app copies seq here when finished
  uint32_t cmd;
  uint32_t a[4];
  int32_t status;  // returncode_t
  uint32_t r[4];
  uint32_t blocks;
  uint16_t rca;
} mailbox_t;

#define MB_MAGIC 0x5DB0C5ED

volatile mailbox_t mb;

// One buffer for both directions; verification builds the expected data a
// block at a time in `expect`.
static uint8_t buf[BUF_BYTES] __attribute__((aligned(4)));
static uint8_t expect[SDMMC_BLOCK_SIZE] __attribute__((aligned(4)));
#define wbuf buf
#define rbuf buf
static uint32_t card_blocks;
static uint16_t rca;
static uint32_t freq;

static uint32_t now_ms(void) {
  uint32_t t = 0;
  libtock_alarm_command_read(&t);
  return (uint32_t)((uint64_t)t * 1000u / freq);
}

static void fill_pattern(uint8_t* out, uint32_t lba, uint32_t count, uint32_t seed) {
  uint32_t* w = (uint32_t*)out;
  for (uint32_t b = 0; b < count; b++) {
    uint32_t x = (lba + b) * 0x9E3779B9u ^ seed;
    for (uint32_t i = 0; i < SDMMC_BLOCK_SIZE / 4; i++) {
      x ^= x << 13;
      x ^= x >> 17;
      x ^= x << 5;  // xorshift32: every bit toggles across a block
      *w++ = x ^ (lba + b);
    }
  }
}

static bool in_range(uint32_t lba, uint32_t count) {
  return count > 0 && lba < card_blocks && count <= card_blocks - lba;
}

static void print_failure(const char* what, returncode_t rc) {
  sdmmc_error_t e;
  printf("  %s: %s", what, tock_strrcode(rc));
  if (sdmmc_error_info(0, &e) == RETURNCODE_SUCCESS) {
    printf(" (CMD%u stage %u card state %u SR %08lX R1 %08lX)", e.cmd, e.stage, e.card_state, (unsigned long)e.sr,
           (unsigned long)e.r1);
  }
  printf("\r\n");
}

static returncode_t raw_r1(uint8_t index, uint32_t arg, uint8_t rsp, uint32_t* r1) {
  sdmmc_raw_t c = {0};
  c.index = index;
  c.arg = arg;
  c.rsp = rsp;
  returncode_t rc = sdmmc_raw(&c, NULL);
  if (r1) *r1 = c.resp[0];
  return rc;
}

static returncode_t do_init(void) {
  returncode_t rc = sdmmc_init(&card_blocks);
  if (rc != RETURNCODE_SUCCESS) return rc;
  sdmmc_info_t info;
  rc = sdmmc_get_info(&info);
  if (rc != RETURNCODE_SUCCESS) return rc;
  rca = info.rca;
  mb.blocks = card_blocks;
  mb.rca = rca;
  mb.r[0] = card_blocks;
  mb.r[1] = info.clock_hz;
  mb.r[2] = info.bus_width;
  // flags: bit0 SDHC, bit1 data after erase is 1s (SCR DATA_STAT_AFTER_ERASE),
  // bit2 high speed supported (CMD6 group 1 function 1)
  uint32_t f = info.high_capacity ? 1 : 0;
  if (info.scr[1] & 0x80) f |= 2;
  if (info.switch_valid && (info.switch_status[13] & 0x02)) f |= 4;
  mb.r[3] = f;
  const uint8_t* c = info.cid;
  printf("init: %c%c%c%c%c, %lu blocks, %u-bit %lu Hz, erase->%s, high speed %s\r\n", c[3], c[4], c[5], c[6], c[7],
         (unsigned long)card_blocks, info.bus_width, (unsigned long)info.clock_hz, (f & 2) ? "FF" : "00",
         (f & 4) ? "supported" : "not supported");
  return RETURNCODE_SUCCESS;
}

static returncode_t do_switch_status(void) {
  sdmmc_raw_t c = {0};
  c.index = 6;
  c.arg = 0x00FFFFFF;
  c.rsp = SDMMC_RSP_R1;
  c.data = SDMMC_DATA_READ;
  c.block_len = 64;
  c.block_count = 1;
  returncode_t rc = sdmmc_raw(&c, rbuf);
  if (rc != RETURNCODE_SUCCESS) return rc;
  for (int i = 0; i < 4; i++) {
    mb.r[i] = (uint32_t)rbuf[4 * i] << 24 | (uint32_t)rbuf[4 * i + 1] << 16 | (uint32_t)rbuf[4 * i + 2] << 8 |
              rbuf[4 * i + 3];
  }
  printf("CMD6 check: max current %u mA, group1 support %02X%02X, group1 selected %X\r\n",
         (rbuf[0] << 8) | rbuf[1], rbuf[12], rbuf[13], rbuf[16] & 0xF);
  return RETURNCODE_SUCCESS;
}

static returncode_t do_high_speed(uint32_t hz) {
  sdmmc_raw_t c = {0};
  c.index = 6;
  c.arg = 0x80FFFFF1;  // mode 1 (switch), group 1 = function 1 (high speed), others unchanged
  c.rsp = SDMMC_RSP_R1;
  c.data = SDMMC_DATA_READ;
  c.block_len = 64;
  c.block_count = 1;
  returncode_t rc = sdmmc_raw(&c, rbuf);
  if (rc != RETURNCODE_SUCCESS) return rc;
  uint8_t sel = rbuf[16] & 0xF;
  printf("CMD6 switch: group1 selected %X\r\n", sel);
  if (sel != 1) return RETURNCODE_ENOSUPPORT;
  // The card is now in high speed after at most 8 clocks; then the host follows.
  uint32_t actual = 0;
  rc = sdmmc_set_host_bus(4, hz, &actual);
  if (rc != RETURNCODE_SUCCESS) return rc;
  mb.r[0] = actual;
  printf("host clock %lu Hz\r\n", (unsigned long)actual);
  return RETURNCODE_SUCCESS;
}

static returncode_t do_write(uint32_t lba, uint32_t count, uint32_t seed, uint32_t per) {
  if (!in_range(lba, count)) return RETURNCODE_EINVAL;
  if (per == 0 || per > CHUNK_MAX) per = CHUNK_MAX;
  uint32_t t0 = now_ms();
  for (uint32_t done = 0; done < count;) {
    uint32_t n = count - done < per ? count - done : per;
    fill_pattern(wbuf, lba + done, n, seed);
    returncode_t rc = sdmmc_write(lba + done, n, wbuf);
    if (rc != RETURNCODE_SUCCESS) {
      printf("write failed at LBA %lu\r\n", (unsigned long)(lba + done));
      mb.r[1] = lba + done;
      return rc;
    }
    done += n;
  }
  uint32_t dt = now_ms() - t0;
  mb.r[0] = dt;
  printf("write %lu blocks at %lu, %lu per command, seed %08lX: %lu ms, %lu kB/s\r\n", (unsigned long)count,
         (unsigned long)lba, (unsigned long)per, (unsigned long)seed, (unsigned long)dt,
         dt ? (unsigned long)((uint64_t)count * 512 / dt) : 0);
  return RETURNCODE_SUCCESS;
}

// mode 0: pattern with `arg` as seed; mode 1: every byte equal to `arg`.
static returncode_t do_verify(uint32_t lba, uint32_t count, uint32_t arg, int mode) {
  if (!in_range(lba, count)) return RETURNCODE_EINVAL;
  uint32_t bad = 0, first_bad = 0xFFFFFFFF, max = sdmmc_max_blocks();
  if (max > CHUNK_MAX) max = CHUNK_MAX;
  uint32_t t0 = now_ms();
  for (uint32_t done = 0; done < count;) {
    uint32_t n = count - done < max ? count - done : max;
    returncode_t rc = sdmmc_read(lba + done, n, rbuf);
    if (rc != RETURNCODE_SUCCESS) {
      printf("read failed at LBA %lu\r\n", (unsigned long)(lba + done));
      return rc;
    }
    if (mode == 1) memset(expect, (int)(arg & 0xFF), SDMMC_BLOCK_SIZE);
    for (uint32_t b = 0; b < n; b++) {
      if (mode == 0) fill_pattern(expect, lba + done + b, 1, arg);
      const uint8_t* got = rbuf + b * SDMMC_BLOCK_SIZE;
      if (memcmp(got, expect, SDMMC_BLOCK_SIZE) == 0) continue;
      if (first_bad == 0xFFFFFFFF) first_bad = lba + done + b;
      for (uint32_t i = 0; i < SDMMC_BLOCK_SIZE; i++) bad += got[i] != expect[i];
    }
    done += n;
  }
  uint32_t dt = now_ms() - t0;
  mb.r[0] = bad;
  mb.r[1] = first_bad;
  mb.r[2] = dt;
  if (bad) {
    printf("verify %lu blocks at %lu: %lu bytes differ, first at LBA %lu (%lu ms)\r\n", (unsigned long)count,
           (unsigned long)lba, (unsigned long)bad, (unsigned long)first_bad, (unsigned long)dt);
  } else {
    printf("verify %lu blocks at %lu: match (%lu ms, %lu kB/s)\r\n", (unsigned long)count, (unsigned long)lba,
           (unsigned long)dt, dt ? (unsigned long)((uint64_t)count * 512 / dt) : 0);
  }
  return RETURNCODE_SUCCESS;
}

static returncode_t do_read(uint32_t lba, uint32_t count, uint32_t per) {
  if (!in_range(lba, count)) return RETURNCODE_EINVAL;
  uint32_t max = sdmmc_max_blocks();
  if (per == 0 || per > max) per = max;
  if (per > CHUNK_MAX) per = CHUNK_MAX;
  uint32_t t0 = now_ms();
  for (uint32_t done = 0; done < count;) {
    uint32_t n = count - done < per ? count - done : per;
    returncode_t rc = sdmmc_read(lba + done, n, rbuf);
    if (rc != RETURNCODE_SUCCESS) return rc;
    done += n;
  }
  uint32_t dt = now_ms() - t0;
  mb.r[0] = dt;
  printf("read %lu blocks at %lu, %lu per command: %lu ms, %lu kB/s\r\n", (unsigned long)count, (unsigned long)lba,
         (unsigned long)per, (unsigned long)dt, dt ? (unsigned long)((uint64_t)count * 512 / dt) : 0);
  return RETURNCODE_SUCCESS;
}

static returncode_t do_erase(uint32_t first, uint32_t last, uint32_t kind) {
  if (last < first || !in_range(first, last - first + 1)) return RETURNCODE_EINVAL;
  uint32_t r1 = 0, t0 = now_ms();
  returncode_t rc = raw_r1(32, first, SDMMC_RSP_R1, &r1);
  if (rc == RETURNCODE_SUCCESS) rc = raw_r1(33, last, SDMMC_RSP_R1, &r1);
  if (rc == RETURNCODE_SUCCESS) rc = raw_r1(38, kind, SDMMC_RSP_R1B, &r1);
  uint32_t dt = now_ms() - t0;
  mb.r[0] = dt;
  mb.r[1] = r1;
  if (rc == RETURNCODE_SUCCESS) {
    printf("erase %lu-%lu (CMD38 arg %lu): %lu ms, R1 %08lX\r\n", (unsigned long)first, (unsigned long)last,
           (unsigned long)kind, (unsigned long)dt, (unsigned long)r1);
  }
  return rc;
}

static returncode_t run(uint32_t cmd) {
  uint32_t a0 = mb.a[0], a1 = mb.a[1], a2 = mb.a[2], a3 = mb.a[3];
  switch (cmd) {
    case CMD_PING:
      return RETURNCODE_SUCCESS;
    case CMD_INIT:
      return do_init();
    case CMD_SET_BUS: {
      uint32_t actual = 0;
      returncode_t rc = sdmmc_set_bus(a0, a1, &actual);
      mb.r[0] = actual;
      if (rc == RETURNCODE_SUCCESS) printf("bus %lu-bit at %lu Hz\r\n", (unsigned long)a0, (unsigned long)actual);
      return rc;
    }
    case CMD_HIGH_SPEED:
      return do_high_speed(a0);
    case CMD_WRITE:
      return do_write(a0, a1, a2, a3);
    case CMD_VERIFY:
      return do_verify(a0, a1, a2, 0);
    case CMD_ERASE:
      return do_erase(a0, a1, a2);
    case CMD_VERIFY_FILL:
      return do_verify(a0, a1, a2, 1);
    case CMD_READ:
      return do_read(a0, a1, a2);
    case CMD_SWITCH_STATUS:
      return do_switch_status();
    case CMD_CARD_STATUS: {
      uint32_t r1 = 0;
      returncode_t rc = raw_r1(13, (uint32_t)rca << 16, SDMMC_RSP_R1, &r1);
      mb.r[0] = r1;
      return rc;
    }
    default:
      return RETURNCODE_ENOSUPPORT;
  }
}

int main(void) {
  libtock_alarm_command_get_frequency(&freq);
  libtocksync_alarm_delay_ms(500);
  printf("\r\nsd_hw_test 1.0, mailbox at %p\r\n", (void*)&mb);
  mb.done = mb.seq = 0;
  mb.magic = MB_MAGIC;
  uint32_t last = 0;
  while (1) {
    uint32_t seq = mb.seq;
    if (seq == last) {
      libtocksync_alarm_delay_ms(10);
      continue;
    }
    last = seq;
    for (int i = 0; i < 4; i++) mb.r[i] = 0;
    uint32_t cmd = mb.cmd;
    returncode_t rc = run(cmd);
    if (rc != RETURNCODE_SUCCESS) print_failure("command failed", rc);
    mb.status = rc;
    mb.done = seq;
  }
}
