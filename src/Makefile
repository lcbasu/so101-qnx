# SPDX-License-Identifier: MIT OR Apache-2.0
#
# QNX 8.0 target build. Needs the QNX SDP 8.0 environment sourced
# (qnxsdp-env.sh), which puts qcc on PATH and sets QNX_TARGET.
#
#   make -C src TARGET=aarch64le     # Raspberry Pi 5
#   make -C src TARGET=x86_64        # QEMU x86_64 target
#
# Output: src/build-$(TARGET)/{devs-scsbus,sim-bus,scs-ping,scs-read,scsbus-stat}

TARGET ?= aarch64le
OUT := build-$(TARGET)
QCC := qcc -Vgcc_nto$(TARGET)
CFLAGS ?= -O2 -g
ALL_CFLAGS := -std=gnu11 -D_QNX_SOURCE -Wall -Wextra -Wshadow \
	-Ilibscs -Isimbus -Itools $(CFLAGS)

LIB_SRC := $(wildcard libscs/*.c) simbus/simbus.c simbus/simbus_pty.c
DRV_SRC := $(wildcard devs-scsbus/*.c)
LIB_OBJ := $(LIB_SRC:%.c=$(OUT)/%.o)
DRV_OBJ := $(DRV_SRC:%.c=$(OUT)/%.o)
BINS := $(OUT)/devs-scsbus $(OUT)/sim-bus $(OUT)/scs-ping $(OUT)/scs-read \
	$(OUT)/scsbus-stat

.PHONY: all check-sdp clean
all: check-sdp $(BINS)

check-sdp:
	@command -v qcc >/dev/null || { \
		echo "qcc not found: source qnxsdp-env.sh from QNX SDP 8.0 first"; \
		exit 1; }

$(OUT)/%.o: %.c
	@mkdir -p $(dir $@)
	$(QCC) $(ALL_CFLAGS) -c $< -o $@

$(OUT)/devs-scsbus: $(DRV_OBJ) $(LIB_OBJ)
	$(QCC) -o $@ $^ -lsecpol -lslog2 -lm

$(OUT)/sim-bus: $(OUT)/simbus/sim-bus.o $(LIB_OBJ)
	$(QCC) -o $@ $^ -lm

$(OUT)/scs-%: $(OUT)/tools/scs-%.o $(OUT)/tools/tap.o $(LIB_OBJ)
	$(QCC) -o $@ $^ -lm

$(OUT)/scsbus-stat: $(OUT)/tools/scsbus-stat.o $(LIB_OBJ)
	$(QCC) -o $@ $^ -lm

clean:
	rm -rf build-*
