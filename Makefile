# SPDX-License-Identifier: MIT OR Apache-2.0
#
# Host build: the portable core (src/libscs), the fake servo bus
# (src/simbus), the host tools and every test. Runs on Linux and macOS.
# The QNX driver needs the QNX SDP 8.0 and is built by src/Makefile.
#
#   make test        build and run every C test
#   make sanitize    the same under AddressSanitizer + UBSan
#   make tools       sim-bus, scs-ping, scs-read, scsbus-stat for the host
#   make lint        cppcheck over all C, the driver with the stand-ins
#   make qnx-check   type-check the QNX resource manager (src/devs-scsbus)
#                    against host stand-ins for the SDP headers
#                    (test/qnx-stub); qcc on a target is still the final word

CC ?= cc
BUILD ?= build
CSTD := -std=c11 -D_XOPEN_SOURCE=700 -D_DEFAULT_SOURCE -D_DARWIN_C_SOURCE
WARN := -Wall -Wextra -Wpedantic -Wshadow -Wstrict-prototypes \
	-Wmissing-prototypes -Wformat=2 -Wundef -Werror
CFLAGS ?= -O2 -g
INCLUDES := -Isrc/libscs -Isrc/simbus -Isrc/tools
ALL_CFLAGS := $(CSTD) $(WARN) $(CFLAGS) $(INCLUDES)
LDLIBS := -lm

LIB_SRC := $(wildcard src/libscs/*.c) src/simbus/simbus.c src/simbus/simbus_pty.c
LIB_OBJ := $(LIB_SRC:%.c=$(BUILD)/%.o)
TESTS := $(patsubst test/%.c,$(BUILD)/bin/%,$(wildcard test/test_*.c))
TOOLS := $(BUILD)/sim-bus $(BUILD)/scs-ping $(BUILD)/scs-read \
	$(BUILD)/scsbus-stat

.PHONY: all test sanitize tools lint qnx-check clean
# Keep objects make treats as intermediate, so a rerun rebuilds nothing.
.SECONDARY:
all: $(TESTS) $(TOOLS)

$(BUILD)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(ALL_CFLAGS) -MMD -MP -c $< -o $@

$(BUILD)/libso101.a: $(LIB_OBJ)
	$(AR) rcs $@ $^

$(BUILD)/bin/test_%: $(BUILD)/test/test_%.o $(BUILD)/libso101.a
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

$(BUILD)/sim-bus: $(BUILD)/src/simbus/sim-bus.o $(BUILD)/libso101.a
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

$(BUILD)/scs-%: $(BUILD)/src/tools/scs-%.o $(BUILD)/src/tools/tap.o \
		$(BUILD)/libso101.a
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

$(BUILD)/scsbus-stat: $(BUILD)/src/tools/scsbus-stat.o $(BUILD)/libso101.a
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

tools: $(TOOLS)

test: $(TESTS) $(TOOLS)
	@set -e; for t in $(TESTS); do echo "== $$t"; $$t; done

sanitize:
	$(MAKE) BUILD=build-san \
		CFLAGS="-O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all" \
		test

lint:
	cppcheck --error-exitcode=1 --enable=warning,performance,portability \
		--inline-suppr --std=c11 --quiet -Isrc/libscs -Isrc/simbus \
		-Isrc/tools src/libscs src/simbus src/tools test
	cppcheck --error-exitcode=1 --enable=warning,performance,portability \
		--inline-suppr --std=c11 --quiet -Itest/qnx-stub -Isrc/libscs \
		src/devs-scsbus

QNX_STUB_CFLAGS := -std=gnu11 -D_GNU_SOURCE -D_DARWIN_C_SOURCE $(WARN) \
	-Itest/qnx-stub -Isrc/devs-scsbus $(INCLUDES)

qnx-check:
	@set -e; for f in src/devs-scsbus/*.c; do \
		echo "qnx-check $$f"; \
		$(CC) $(QNX_STUB_CFLAGS) -fsyntax-only $$f; \
	done

clean:
	rm -rf build build-san

-include $(shell find $(BUILD) -name "*.d" 2>/dev/null)
