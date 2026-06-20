# NNA model implementations
# Default: Rust FFI cycle-approximate model
IMPLEMENTATIONS += devices/nna/nna_impl
devices/nna/nna_impl_SRCS = devices/nna/nna_impl.cpp
devices/nna/nna_impl_CFLAGS = -I$(abspath $(CURDIR)/../../nna-model/include)
devices/nna/nna_impl_LDFLAGS = -L$(abspath $(CURDIR)/../../nna-model/target/release) -lnna_model -ldl -lpthread

# DPI co-simulation variant: Verilated SystemVerilog RTL
# Build with: make BUILD_RTL=1 (or add to your config)
# Requires libnna_dpi.so built in sim/nna-dpi/
BUILD_RTL ?= 0
ifeq ($(BUILD_RTL),1)
IMPLEMENTATIONS += devices/nna/nna_dpi
devices/nna/nna_dpi_SRCS = devices/nna/nna_impl.cpp
devices/nna/nna_dpi_CFLAGS = -DUSE_DPI -I$(abspath $(CURDIR)/../../nna-dpi)
devices/nna/nna_dpi_LDFLAGS = -L$(abspath $(CURDIR)/../../nna-dpi/build) -lnna_dpi -lpthread -ldl
endif