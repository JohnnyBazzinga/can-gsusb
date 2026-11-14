# can-gsusb build
#
#   make            build the driver for x86_64 and aarch64le (needs the QNX SDP 8.0
#                   environment: `source ~/qnx800/qnxsdp-env.sh`)
#   make install    copy the binaries to build/stage/<arch>/usr/bin, for mkqnximage
#   make test       build and run the host unit tests (no SDP needed)
#                   (tests/target/ holds the tests that run on a QNX target)
#   make clean
#
# Output: build/<arch>/can-gsusb, plus the example clients qcandump and qcansend

ARCHS  ?= x86_64 aarch64le
BUILD  ?= build

SRCS   := $(wildcard src/*.c)
HDRS   := $(wildcard src/*.h)

# Hardware-independent sources, also compiled natively for the unit tests.
PORTABLE_SRCS := src/bittiming.c src/gsusb_proto.c src/frame_ring.c

WARNINGS := -Wall -Wextra -Wshadow -Wredundant-decls -Werror
CFLAGS   ?= -O2 -g
# Static libcan pulls in the resource-manager and security-policy libraries.
# libham is linked statically so the driver also starts on images without it.
LIBS     := -lcan -Wl,-Bstatic -lham -Wl,-Bdynamic -lusbdi -lsecpol -lslog2

.PHONY: all install test clean $(ARCHS)

all: $(ARCHS)

TOOLS := qcandump qcansend

$(ARCHS): %: $(BUILD)/%/can-gsusb $(addprefix $(BUILD)/%/,$(TOOLS)) $(BUILD)/%/holdthread

# Helper for the tests that run on the target (tests/target/).
$(BUILD)/%/holdthread: tests/target/holdthread.c
	@mkdir -p $(dir $@)
	qcc -Vgcc_nto$* -std=gnu11 $(WARNINGS) $(CFLAGS) -o $@ $<

# Example clients: one source file each, no driver code linked in.
$(BUILD)/x86_64/q%: tools/q%.c tools/canio.h
	@mkdir -p $(dir $@)
	qcc -Vgcc_ntox86_64 -std=gnu11 $(WARNINGS) $(CFLAGS) -o $@ $<

$(BUILD)/aarch64le/q%: tools/q%.c tools/canio.h
	@mkdir -p $(dir $@)
	qcc -Vgcc_ntoaarch64le -std=gnu11 $(WARNINGS) $(CFLAGS) -o $@ $<

$(BUILD)/%/can-gsusb: $(SRCS) $(HDRS)
	@test -n "$(QNX_HOST)" || { echo "QNX_HOST is not set: source qnxsdp-env.sh first"; exit 1; }
	@mkdir -p $(dir $@)
	qcc -Vgcc_nto$* -std=gnu11 $(WARNINGS) $(CFLAGS) -Isrc -o $@ $(SRCS) $(LIBS)

# Installs into a staging tree laid out like $QNX_TARGET, which mkqnximage
# can use as a repository (see image/README.md).
INSTALL_ROOT ?= $(BUILD)/stage

install: all
	@for arch in $(ARCHS); do \
		mkdir -p $(INSTALL_ROOT)/$$arch/usr/bin; \
		cp $(BUILD)/$$arch/can-gsusb $(addprefix $(BUILD)/$$arch/,$(TOOLS)) $(INSTALL_ROOT)/$$arch/usr/bin/; \
		echo "installed $$arch binaries in $(INSTALL_ROOT)/$$arch/usr/bin"; \
	done

test: $(BUILD)/host/test_main
	$(BUILD)/host/test_main

$(BUILD)/host/test_main: tests/test_main.c $(PORTABLE_SRCS) $(HDRS)
	@mkdir -p $(dir $@)
	$(CC) -std=c11 $(WARNINGS) -O1 -g -fsanitize=address,undefined -Isrc -o $@ tests/test_main.c $(PORTABLE_SRCS) -lpthread

clean:
	rm -rf $(BUILD)
