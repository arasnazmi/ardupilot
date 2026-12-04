##############################################################################
# ChibiOS static-library build for the AP_HAL_ChibiOS_K3 board (Gemstone O1 R5F).
#
# Produces libch.a from ChibiOS RT + XHAL (modules/ChibiOS-R5F), using the
# fragments of the upstream demos/various/RT-XHAL-T3-GEM-O1 demo. main.c is
# omitted; ArduPilot provides the application and main().
#
# Driven by Tools/ardupilotwaf/chibios_k3.py via `make lib` and `make pass`.
# Expects CHIBIOS, BUILDDIR and HWDEF_DIR to be passed in on the command line.
##############################################################################

# ---- global options (mirror the RT-XHAL-T3-GEM-O1 Makefile) ----
USE_OPT ?= -O2 -ggdb -fomit-frame-pointer -falign-functions=16
USE_COPT ?=
USE_CPPOPT ?= -fno-rtti
USE_LINK_GC ?= yes
USE_LDOPT ?= --entry=_vectors
USE_LTO ?= no
USE_THUMB ?= no
USE_VERBOSE_COMPILE ?= no
USE_SMART_BUILD ?= yes

# Banked mode stacks. The sys stack is sized in AM67_R5F.ld (Q-25).
USE_SYSTEM_STACKSIZE ?= 0x800
USE_IRQ_STACKSIZE ?= 0x400
USE_FIQ_STACKSIZE ?= 0x100
USE_SUPERVISOR_STACKSIZE ?= 0x100
USE_UND_STACKSIZE ?= 0x100
USE_ABT_STACKSIZE ?= 0x100
USE_FPU ?= hard

# Project name -> lib$(PROJECT).a == libch.a
PROJECT = ch

# CHIBIOS, BUILDDIR and HWDEF_DIR are passed in by waf.
CONFDIR  := $(HWDEF_DIR)/cfg
BUILDDIR ?= ./build
DEPDIR   := $(BUILDDIR)/.dep

# Target settings.
MCU = cortex-r5

# ---- ChibiOS fragments: the RT-XHAL-T3-GEM-O1 set ----
include $(CHIBIOS)/os/license/license.mk
include $(CHIBIOS)/os/common/startup/ARMCRx/compilers/GCC/mk/startup_am67r5f.mk
include $(CHIBIOS)/os/common/oop/oop.mk
include $(CHIBIOS)/os/common/utils/utils.mk
include $(CHIBIOS)/os/xhal/xhal.mk
include $(CHIBIOS)/os/xhal/ports/TI/AM67/platform.mk
include $(CHIBIOS)/os/hal/boards/T3_GEM_O1/board.mk
include $(CHIBIOS)/os/rt/rt.mk
include $(CHIBIOS)/os/common/ports/ARMv7-R/compilers/GCC/mk/port_am67.mk

# Linker script (used for the AP final link, not for the lib archive).
LDSCRIPT = $(HWDEF_DIR)/AM67_R5F.ld

# ChibiOS sources + board boot infra (resource table, remoteproc trace,
# stack painting, the shared-memory MAVLink rings and parameter storage to
# Linux, and the remoteproc mailbox).
CSRC = $(ALLCSRC) \
       $(HWDEF_DIR)/boot/rsc_table.c \
       $(HWDEF_DIR)/boot/trace.c \
       $(HWDEF_DIR)/boot/stack_paint.c \
       $(HWDEF_DIR)/boot/ipc_ring.c \
       $(HWDEF_DIR)/boot/ipc_storage.c \
       $(HWDEF_DIR)/boot/am67_mailbox.c
CPPSRC  = $(ALLCPPSRC)
ACSRC   =
ACPPSRC =
TCSRC   =
TCPPSRC =
ASMSRC  = $(ALLASMSRC)
ASMXSRC = $(ALLXASMSRC)

INCDIR = $(CONFDIR) $(ALLINC) $(HWDEF_DIR)/boot

AOPT = -marm
TOPT = -mthumb -DTHUMB
CWARN   = -Wall -Wextra -Wundef -Wstrict-prototypes
CPPWARN = -Wall -Wextra -Wundef

# The core feature set comes from the AM67R5F startup device (crparams.h).
UDEFS   =
UADEFS  =
UINCDIR =
ULIBDIR =
ULIBS   =

RULESPATH = $(CHIBIOS)/os/common/startup/ARMCRx/compilers/GCC
include $(RULESPATH)/mk/arm-none-eabi.mk
include $(RULESPATH)/mk/rules.mk

# ---- extra targets used by chibios_k3.py ----
# Emit the include-dir list and the defines the fragments add, so the AP
# objects that use ch.h/hal.h find the ChibiOS headers and see them exactly as
# libch.a was built (CORTEX_USE_FPU changes the port's context structures,
# OOP_USE_CHIBIOS selects the XHAL object model). Include paths are absolute
# (CHIBIOS/HWDEF_DIR are passed absolute); one entry per line.
.PHONY: pass
pass:
	@mkdir -p $(BUILDDIR)
	@echo "$(INCDIR) $(DINCDIR) $(UINCDIR)" | tr ' ' '\n' | sed '/^$$/d' | sort -u > $(BUILDDIR)/include_dirs
	@echo "$(DDEFS) $(UDEFS)" | tr ' ' '\n' | sed '/^$$/d' > $(BUILDDIR)/defines
	@echo Wrote $(BUILDDIR)/include_dirs $(BUILDDIR)/defines
