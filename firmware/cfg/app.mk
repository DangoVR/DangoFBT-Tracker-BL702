# Timing probes need ZCSTACKS for readout.
ZC_DIAGNOSTICS ?= 0
ifneq ($(filter 1,$(ZC_PATH_DIAG) $(ZC_TDMA_DIAG)),)
override ZC_DIAGNOSTICS := 1
endif
ifeq ($(ZC_DIAGNOSTICS),0)
# Production output uses fixed-point formatting, never %e/%g.
CONFIG_VSNPRINTF_FLOAT_EX := n
CONFIG_BACKTRACE := n
CONFIG_COREDUMP := n
else ifeq ($(ZC_DIAGNOSTICS),1)
CONFIG_VSNPRINTF_FLOAT_EX := y
else
$(error ZC_DIAGNOSTICS must be 0 or 1)
endif
cmake_definition += -DZC_DIAGNOSTICS=$(ZC_DIAGNOSTICS)
