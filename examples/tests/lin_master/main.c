// LIN A master test for Chameleon (kernel driver 0x90002, boards/chameleon/src/lin.rs).
//
// At 19200 baud, every 100 ms:
//   - publish ID 0x10, 2 bytes: a counter and 0xA5, enhanced checksum
//   - subscribe ID 0x20, 2 bytes, enhanced checksum. With no slave answering
//     this ends in NO_RESPONSE (error bit 4), which is expected.
// Once a second it prints a summary to the console (RTT).

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include <libtock-sync/services/alarm.h>
#include <libtock/tock.h>

#define LIN_DRIVER 0x90002

#define CMD_ENABLE    1
#define CMD_PUBLISH   2
#define CMD_SUBSCRIBE 3

#define PUBLISH_ID   0x10
#define SUBSCRIBE_ID 0x20

static volatile bool done;
static volatile uint32_t done_errors, done_id, done_len;

static void frame_done(int errors, int id, int len, void* ud __attribute__((unused))) {
  done_errors = (uint32_t) errors;
  done_id     = (uint32_t) id;
  done_len    = (uint32_t) len;
  done        = true;
}

// Run one frame; returns the error bits, or 0x8000_0000 | returncode if the
// command itself was refused.
static uint32_t run_frame(uint32_t cmd, uint32_t id, uint32_t len) {
  done = false;
  syscall_return_t r = command(LIN_DRIVER, cmd, (int) id, (int) len);
  int rc = tock_command_return_novalue_to_returncode(r);
  if (rc != RETURNCODE_SUCCESS) return 0x80000000u | (uint32_t) (-rc);
  yield_for((bool*) &done);
  return done_errors;
}

int main(void) {
  static uint8_t tx[2];
  static uint8_t rx[8];

  if (!driver_exists(LIN_DRIVER)) {
    printf("lin_master: no LIN driver in this kernel\r\n");
    return -1;
  }
  subscribe_return_t sr  = subscribe(LIN_DRIVER, 0, frame_done, NULL);
  allow_ro_return_t aro  = allow_readonly(LIN_DRIVER, 0, tx, sizeof(tx));
  allow_rw_return_t arw  = allow_readwrite(LIN_DRIVER, 0, rx, sizeof(rx));
  if (!sr.success || !aro.success || !arw.success) {
    printf("lin_master: subscribe/allow failed\r\n");
    return -1;
  }

  int rc = tock_command_return_novalue_to_returncode(command(LIN_DRIVER, CMD_ENABLE, 19200, 0));
  printf("lin_master: enable at 19200 -> %d\r\n", rc);
  if (rc != RETURNCODE_SUCCESS) return -1;

  uint32_t n = 0, pub_ok = 0, pub_err = 0, sub_ok = 0, sub_err = 0;
  uint32_t last_pub_err = 0, last_sub_err = 0;
  while (1) {
    tx[0] = (uint8_t) n;
    tx[1] = 0xA5;
    uint32_t e = run_frame(CMD_PUBLISH, PUBLISH_ID, sizeof(tx));
    if (e == 0) pub_ok++; else { pub_err++; last_pub_err = e; }

    libtocksync_alarm_delay_ms(10);

    e = run_frame(CMD_SUBSCRIBE, SUBSCRIBE_ID, 2);
    if (e == 0) {
      sub_ok++;
    } else {
      sub_err++;
      last_sub_err = e;
    }

    n++;
    if (n % 10 == 0) {
      printf("lin %lu: pub ok %lu err %lu (last 0x%lx) | sub ok %lu err %lu (last 0x%lx) rx %02x %02x\r\n",
             (unsigned long) n, (unsigned long) pub_ok, (unsigned long) pub_err,
             (unsigned long) last_pub_err, (unsigned long) sub_ok, (unsigned long) sub_err,
             (unsigned long) last_sub_err, rx[0], rx[1]);
    }
    libtocksync_alarm_delay_ms(90);
  }
}
