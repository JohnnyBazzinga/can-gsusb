# can-gsusb build
#
#   make            build the driver for x86_64 and aarch64le (needs the QNX SDP 8.0
#                   environment: `source ~/qnx800/qnxsdp-env.sh`)
#   make demo       build the CANopen demonstration, build/<arch>/canopen-node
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

# The usage text lives in src/can-gsusb.use: it is compiled into the driver
# for -h, and attached to the binary for the QNX `use` command.
$(BUILD)/usage.inc: src/can-gsusb.use
	@mkdir -p $(dir $@)
	sed -e 's/\\/\\\\/g' -e 's/"/\\"/g' -e 's/%C/can-gsusb/g' -e 's/.*/"&\\n"/' $< >$@

$(BUILD)/%/can-gsusb: $(SRCS) $(HDRS) $(BUILD)/usage.inc
	@test -n "$(QNX_HOST)" || { echo "QNX_HOST is not set: source qnxsdp-env.sh first"; exit 1; }
	@mkdir -p $(dir $@)
	qcc -Vgcc_nto$* -std=gnu11 $(WARNINGS) $(CFLAGS) -Isrc -I$(BUILD) -o $@ $(SRCS) $(LIBS)
	usemsg $@ src/can-gsusb.use

# CANopen demonstration (demo/canopen): CANopenNode with a QNX CAN driver
# layer. The stack is a git submodule: git submodule update --init
CO_DIR  := demo/canopen/CANopenNode
CO_SRCS := demo/canopen/main.c demo/canopen/CO_driver_qnx.c \
           $(CO_DIR)/CANopen.c $(CO_DIR)/example/OD.c \
           $(addprefix $(CO_DIR)/301/,CO_ODinterface.c CO_NMT_Heartbeat.c CO_HBconsumer.c CO_Emergency.c \
               CO_SDOserver.c CO_SDOclient.c CO_TIME.c CO_SYNC.c CO_PDO.c CO_fifo.c crc16-ccitt.c) \
           $(CO_DIR)/303/CO_LEDs.c $(CO_DIR)/309/CO_gateway_ascii.c

.PHONY: demo
demo: $(addprefix $(BUILD)/,$(addsuffix /canopen-node,$(ARCHS)))

$(BUILD)/%/canopen-node: $(CO_SRCS) demo/canopen/CO_driver_target.h
	@test -f $(CO_DIR)/CANopen.c || { echo "CANopenNode is missing: run git submodule update --init"; exit 1; }
	@mkdir -p $(dir $@)
	qcc -Vgcc_nto$* -std=gnu11 -Wall $(CFLAGS) -Idemo/canopen -I$(CO_DIR) -I$(CO_DIR)/example -o $@ $(CO_SRCS)

# Installs into a staging tree laid out like $QNX_TARGET, which mkqnximage
# can use as a repository (see image/README.md).
INSTALL_ROOT ?= $(BUILD)/stage

install: all demo
	@for arch in $(ARCHS); do \
		mkdir -p $(INSTALL_ROOT)/$$arch/usr/bin; \
		cp $(BUILD)/$$arch/can-gsusb $(addprefix $(BUILD)/$$arch/,$(TOOLS)) $(INSTALL_ROOT)/$$arch/usr/bin/; \
		cp $(BUILD)/$$arch/canopen-node $(INSTALL_ROOT)/$$arch/usr/bin/; \
		cp demo/canopen/demo.sh $(INSTALL_ROOT)/$$arch/usr/bin/canopen-demo.sh; \
		echo "installed $$arch binaries in $(INSTALL_ROOT)/$$arch/usr/bin"; \
	done

test: $(BUILD)/host/test_main $(BUILD)/host/test_transport $(BUILD)/host/test_transport_tsan
	$(BUILD)/host/test_main
	$(BUILD)/host/test_transport
	$(NO_ASLR) $(BUILD)/host/test_transport_tsan

$(BUILD)/host/test_main: tests/test_main.c $(PORTABLE_SRCS) $(HDRS)
	@mkdir -p $(dir $@)
	$(CC) -std=c11 $(WARNINGS) -O1 -g -fsanitize=address,undefined -Isrc -o $@ tests/test_main.c $(PORTABLE_SRCS) -lpthread

# The gs_usb transport against a simulated USB stack and simulated adapters
# (tests/fake_usb), once with the address sanitizer and once with the thread
# sanitizer.
TRANSPORT_TEST_SRCS := tests/test_transport.c tests/fake_usb/fake_usbdi.c src/transport_gsusb.c $(PORTABLE_SRCS)
TRANSPORT_TEST_DEPS := $(TRANSPORT_TEST_SRCS) $(HDRS) $(wildcard tests/fake_usb/*.h tests/fake_usb/sys/*.h)
TRANSPORT_TEST_CC    = $(CC) -std=gnu11 $(WARNINGS) -O1 -g -Itests/fake_usb -Isrc
# The thread sanitizer of some compilers does not start under the address
# space randomisation of newer Linux kernels; setarch -R switches it off.
NO_ASLR := $(shell command -v setarch >/dev/null 2>&1 && echo setarch $$(uname -m) -R)

$(BUILD)/host/test_transport: $(TRANSPORT_TEST_DEPS)
	@mkdir -p $(dir $@)
	$(TRANSPORT_TEST_CC) -fsanitize=address,undefined -o $@ $(TRANSPORT_TEST_SRCS) -lpthread

$(BUILD)/host/test_transport_tsan: $(TRANSPORT_TEST_DEPS)
	@mkdir -p $(dir $@)
	$(TRANSPORT_TEST_CC) -fsanitize=thread -o $@ $(TRANSPORT_TEST_SRCS) -lpthread

clean:
	rm -rf $(BUILD)
