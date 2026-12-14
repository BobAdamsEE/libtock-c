// SD card read/write check for Chameleon (kernel driver 0x50005, which needs a
// kernel built with the sd_write feature for the write steps).
//
// It changes nothing on the card in the end: the test region is saved first
// and written back last.
//
//   1. Initialize, print the card's identity (no serial number) and bus.
//   2. Reads: LBA 0 three times, compared; 1 MiB from LBA 0, timed.
//   3. Save the last REGION blocks of the card (read twice, compared).
//   4. Wait for the host. The app prints the address of `go` and of the saved
//      copy, so the host can back the region up over SWD first, then write
//      GO_MAGIC to `go`. Nothing has been written to the card before this.
//   5. Pattern A: one single-block write, then a multi-block write of the rest.
//      Read back and compare.
//   6. Pattern B, every bit of A inverted, as one multi-block write. Compare.
//      Every bit of the region has now been written as both 0 and 1.
//   7. Write the saved data back and compare.
//
// If a step after the first write fails, it still restores the region.
// The last line is `@@SDRW PASS` or `@@SDRW FAIL <step>`.

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <libtock-sync/services/alarm.h>
#include <libtock/peripherals/syscalls/alarm_syscalls.h>
#include <libtock/services/alarm.h>

#include "sdmmc.h"

#define REGION 32  // blocks at the end of the card
#define REGION_BYTES (REGION * SDMMC_BLOCK_SIZE)
#define GO_MAGIC 0x60D0600Du
#define READ_TIME_BLOCKS 2048  // 1 MiB

static uint8_t saved[REGION_BYTES] __attribute__((aligned(4)));
static uint8_t check[REGION_BYTES] __attribute__((aligned(4)));
static uint8_t pattern[REGION_BYTES] __attribute__((aligned(4)));

// Set by the host over SWD to allow the write steps.
volatile uint32_t go = 0;

static uint32_t now_ms(void) {
  uint32_t t = 0;
  libtock_alarm_command_read(&t);
  return libtock_alarm_ticks_to_ms(t);
}

static uint32_t crc32(const uint8_t* p, uint32_t len) {
  uint32_t crc = 0xFFFFFFFFu;
  for (uint32_t i = 0; i < len; i++) {
    crc ^= p[i];
    for (int b = 0; b < 8; b++) crc = (crc >> 1) ^ (0xEDB88320u & -(crc & 1));
  }
  return ~crc;
}

static void print_error(const char* what, returncode_t rc) {
  printf("%s: %s\r\n", what, tock_strrcode(rc));
  sdmmc_error_t e;
  if (sdmmc_error_info(0, &e) == RETURNCODE_SUCCESS) {
    printf("  CMD%u stage %u card state %u SR %08lX R1 %08lX\r\n", e.cmd, e.stage, e.card_state,
           (unsigned long)e.sr, (unsigned long)e.r1);
  }
}

// Read `count` blocks in chunks the driver accepts.
static returncode_t read_blocks(uint32_t lba, uint32_t count, uint8_t* buf) {
  uint32_t max = sdmmc_max_blocks();
  while (count) {
    uint32_t n = count < max ? count : max;
    returncode_t rc = sdmmc_read(lba, n, buf);
    if (rc != RETURNCODE_SUCCESS) return rc;
    lba += n;
    count -= n;
    buf += n * SDMMC_BLOCK_SIZE;
  }
  return RETURNCODE_SUCCESS;
}

// Compare the card at `lba` with `want`; prints the first few differences.
static bool verify(uint32_t lba, const uint8_t* want, const char* what) {
  returncode_t rc = read_blocks(lba, REGION, check);
  if (rc != RETURNCODE_SUCCESS) {
    print_error(what, rc);
    return false;
  }
  uint32_t bad = 0;
  for (uint32_t i = 0; i < REGION_BYTES; i++) {
    if (check[i] != want[i]) {
      if (bad < 4) {
        printf("  LBA %lu +%lu: card %02X want %02X\r\n", (unsigned long)(lba + i / SDMMC_BLOCK_SIZE),
               (unsigned long)(i % SDMMC_BLOCK_SIZE), check[i], want[i]);
      }
      bad++;
    }
  }
  if (bad) {
    printf("%s: %lu byte(s) differ\r\n", what, (unsigned long)bad);
    return false;
  }
  printf("%s: %u blocks match, CRC32 %08lX\r\n", what, REGION, (unsigned long)crc32(check, REGION_BYTES));
  return true;
}

static void make_pattern(uint32_t lba, bool invert) {
  uint32_t* w = (uint32_t*)pattern;
  for (uint32_t i = 0; i < REGION_BYTES / 4; i++) {
    uint32_t block = lba + i / (SDMMC_BLOCK_SIZE / 4);
    uint32_t v = (block << 8) ^ (i * 0x9E3779B9u) ^ 0xC4A3E1E0u;
    w[i] = invert ? ~v : v;
  }
}

static returncode_t timed_write(uint32_t lba, uint32_t count, const uint8_t* buf, const char* what) {
  uint32_t t0 = now_ms();
  returncode_t rc = sdmmc_write(lba, count, buf);
  uint32_t dt = now_ms() - t0;
  if (rc != RETURNCODE_SUCCESS) print_error(what, rc);
  else printf("%s: %lu block(s) at LBA %lu in %lu ms\r\n", what, (unsigned long)count, (unsigned long)lba,
              (unsigned long)dt);
  return rc;
}

// Reads the first REGION blocks at the current width into `check`, then on a
// 1-bit bus into `pattern`, and compares. Also prints which bit positions ever
// read as 1: in 4-bit mode bits 0/4 come from DAT0, 1/5 DAT1, 2/6 DAT2, 3/7 DAT3.
static bool bus_lines_ok(uint8_t width) {
  uint32_t clock = 0;
  if (width != 4) {
    printf("data lines: bus is %u-bit, nothing to compare\r\n", width);
    return width == 1;
  }
  if (read_blocks(0, REGION, check) != RETURNCODE_SUCCESS) return false;
  uint8_t or4 = 0;
  for (uint32_t i = 0; i < REGION_BYTES; i++) or4 |= check[i];
  returncode_t rc = sdmmc_set_bus(1, 25000000, &clock);
  if (rc != RETURNCODE_SUCCESS) {
    print_error("set 1-bit bus", rc);
    return false;
  }
  rc = read_blocks(0, REGION, pattern);
  returncode_t rc4 = sdmmc_set_bus(4, 25000000, &clock);
  if (rc != RETURNCODE_SUCCESS) {
    print_error("1-bit read", rc);
    return false;
  }
  if (rc4 != RETURNCODE_SUCCESS) {
    print_error("back to 4-bit", rc4);
    return false;
  }
  uint8_t or1 = 0, diff_bits = 0;
  uint32_t diff = 0;
  for (uint32_t i = 0; i < REGION_BYTES; i++) {
    or1 |= pattern[i];
    if (pattern[i] != check[i]) {
      diff++;
      diff_bits |= pattern[i] ^ check[i];
    }
  }
  printf("data lines: LBA 0-%u, bits ever 1: 4-bit %02X, 1-bit %02X; %lu byte(s) differ, in bits %02X\r\n",
         REGION - 1, or4, or1, (unsigned long)diff, diff_bits);
  if (diff) {
    static const char* const LINE[4] = {"DAT0", "DAT1", "DAT2", "DAT3"};
    for (int l = 0; l < 4; l++) {
      if (diff_bits & (0x11 << l)) printf("  %s disagrees with the 1-bit read\r\n", LINE[l]);
    }
    return false;
  }
  return true;
}

static bool restore(uint32_t lba) {
  if (timed_write(lba, REGION, saved, "restore write") != RETURNCODE_SUCCESS) return false;
  return verify(lba, saved, "restore verify");
}

int main(void) {
  // Give the host time to attach an RTT reader.
  libtocksync_alarm_delay_ms(1500);
  printf("\r\nsd_rw_test 1.0\r\n");

  if (!sdmmc_exists()) {
    printf("no sdmmc driver\r\n@@SDRW FAIL driver\r\n");
    return 0;
  }
  printf("card detect: %s\r\n", sdmmc_card_present() ? "present" : "absent");

  uint32_t blocks = 0;
  returncode_t rc = sdmmc_init(&blocks);
  if (rc != RETURNCODE_SUCCESS) {
    print_error("init", rc);
    printf("@@SDRW FAIL init\r\n");
    return 0;
  }
  sdmmc_info_t info;
  sdmmc_get_info(&info);
  const uint8_t* c = info.cid;
  printf("card: MID %02X OID %c%c PNM %c%c%c%c%c PRV %u.%u MDT %u-%02u\r\n", c[0], c[1], c[2], c[3], c[4], c[5],
         c[6], c[7], c[8] >> 4, c[8] & 0xF, 2000 + (((c[13] & 0xF) << 4) | (c[14] >> 4)), c[14] & 0xF);
  printf("      %lu blocks (%lu MiB), %s, %u-bit at %lu Hz%s\r\n", (unsigned long)blocks,
         (unsigned long)(blocks / 2048), info.high_capacity ? "SDHC/SDXC" : "SDSC", info.bus_width,
         (unsigned long)info.clock_hz, info.bus_fallback ? " (fell back from 4-bit)" : "");
  printf("      write protect: card-side only (microSD has no switch); CSD PERM %u TMP %u\r\n",
         (info.csd[14] >> 5) & 1, (info.csd[14] >> 4) & 1);

  // ---- reads ----
  if ((rc = read_blocks(0, 1, saved)) != RETURNCODE_SUCCESS) {
    print_error("read LBA 0", rc);
    printf("@@SDRW FAIL read\r\n");
    return 0;
  }
  bool same = true;
  for (int i = 0; i < 2; i++) {
    if (read_blocks(0, 1, check) != RETURNCODE_SUCCESS || memcmp(saved, check, SDMMC_BLOCK_SIZE)) same = false;
  }
  printf("LBA 0 read 3 times: %s, signature %02X %02X\r\n", same ? "identical" : "DIFFERENT", saved[510],
         saved[511]);
  if (!same) {
    printf("@@SDRW FAIL read-repeat\r\n");
    return 0;
  }
  uint32_t t0 = now_ms();
  for (uint32_t lba = 0; lba < READ_TIME_BLOCKS; lba += REGION) {
    if ((rc = read_blocks(lba, REGION, check)) != RETURNCODE_SUCCESS) {
      print_error("timed read", rc);
      printf("@@SDRW FAIL read-1MiB\r\n");
      return 0;
    }
  }
  uint32_t dt = now_ms() - t0;
  printf("read 1 MiB in %lu ms (%lu kB/s)\r\n", (unsigned long)dt, dt ? (unsigned long)(1048576u / dt) : 0);

  // ---- every data line: 4-bit read against a DAT0-only (1-bit) read ----
  // A data line stuck low reads as zeros with a zero CRC, which is a valid
  // CRC for zero data, so the controller reports no error. Only a comparison
  // with a read that doesn't use the line catches it.
  if (!bus_lines_ok(info.bus_width)) {
    printf("@@SDRW FAIL data-lines (nothing written)\r\n");
    while (1) libtocksync_alarm_delay_ms(1000);
  }

  // ---- save the test region ----
  uint32_t lba = blocks - REGION;
  if (read_blocks(lba, REGION, saved) != RETURNCODE_SUCCESS || read_blocks(lba, REGION, check) != RETURNCODE_SUCCESS ||
      memcmp(saved, check, REGION_BYTES)) {
    printf("could not read the test region the same way twice\r\n@@SDRW FAIL save\r\n");
    return 0;
  }
  printf("saved LBA %lu-%lu, CRC32 %08lX, copy at %p (%u bytes)\r\n", (unsigned long)lba,
         (unsigned long)(lba + REGION - 1), (unsigned long)crc32(saved, REGION_BYTES), saved, REGION_BYTES);

  // ---- wait for the host ----
  printf("waiting: write %08lX to %p to start writing\r\n", (unsigned long)GO_MAGIC, (void*)&go);
  uint32_t waited = 0;
  while (go != GO_MAGIC) {
    libtocksync_alarm_delay_ms(200);
    if (++waited % 50 == 0) printf("still waiting (%lu s)\r\n", (unsigned long)(waited / 5));
  }
  printf("go\r\n");

  // ---- pattern A: single-block then multi-block ----
  const char* failed = NULL;
  make_pattern(lba, false);
  if (timed_write(lba, 1, pattern, "A single-block write") != RETURNCODE_SUCCESS) failed = "write-single";
  else if (timed_write(lba + 1, REGION - 1, pattern + SDMMC_BLOCK_SIZE, "A multi-block write") != RETURNCODE_SUCCESS)
    failed = "write-multi";
  else if (!verify(lba, pattern, "A verify")) failed = "verify-A";

  // ---- pattern B: inverted, one multi-block write ----
  if (!failed) {
    make_pattern(lba, true);
    if (timed_write(lba, REGION, pattern, "B multi-block write") != RETURNCODE_SUCCESS) failed = "write-B";
    else if (!verify(lba, pattern, "B verify")) failed = "verify-B";
  }

  // ---- restore, always ----
  bool restored = restore(lba);
  if (!restored) {
    printf("RESTORE FAILED: the saved copy is still in RAM at %p\r\n", saved);
    printf("@@SDRW FAIL restore%s%s\r\n", failed ? " after " : "", failed ? failed : "");
  } else if (failed) {
    printf("@@SDRW FAIL %s (region restored)\r\n", failed);
  } else {
    printf("@@SDRW PASS\r\n");
  }
  // Keep the process alive so the saved copy stays readable over SWD.
  while (1) libtocksync_alarm_delay_ms(1000);
}
