# SD card test executor for Chameleon, driven over SWD by
# tools/sd_hw_test.py. Needs a kernel built with the sd_write feature.

TOCK_USERLAND_BASE_DIR = ../../..

PACKAGE_NAME = sd_hw_test

C_SRCS := $(wildcard *.c)

# Two 32 KiB buffers are static; the stack only holds small locals.
STACK_SIZE = 4096
APP_HEAP_SIZE = 1024

include $(TOCK_USERLAND_BASE_DIR)/AppMakefile.mk
