# SD card read/write check for Chameleon: see main.c. Needs a kernel built
# with the sd_write feature.

TOCK_USERLAND_BASE_DIR = ../../..

PACKAGE_NAME = sd_rw_test

C_SRCS := $(wildcard *.c)

# The three 16 KiB buffers are static; the stack only holds small locals.
STACK_SIZE = 4096
APP_HEAP_SIZE = 1024

include $(TOCK_USERLAND_BASE_DIR)/AppMakefile.mk
