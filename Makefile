CC      ?= gcc
CFLAGS  ?= -O3 -Wall -Wextra -Iinclude
LDFLAGS ?= -Wl,-rpath,'$$ORIGIN/../lib'

LIBS := \
	lib/libbigusbdac.so.0.1.0 \
	lib/bigusbdac.pc

BINS := \
	bin/bigusbdac_ctl \
	bin/bigusbdac_pal_tx

ALL_BINS := \
	$(BINS) \
	bin/pal_intel_tx \
	bin/pal_radeon_tx \
	bin/pal_nvidia_tx \
	bin/sstv_encode \
	bin/sstv_tx

.PHONY: all lib tools intel intel-static radeon radeon-static nvidia \
	nvidia-static sstv setup install clean

all: lib tools intel radeon nvidia sstv

lib: $(LIBS)

lib/libbigusbdac.so.0.1.0: lib/libbigusbdac.c include/bigusbdac.h
	@mkdir -p lib
	$(CC) $(CFLAGS) -fPIC -shared -Wl,-soname,libbigusbdac.so.0 \
		-o $@ lib/libbigusbdac.c -lm
	ln -sf libbigusbdac.so.0.1.0 lib/libbigusbdac.so.0
	ln -sf libbigusbdac.so.0     lib/libbigusbdac.so

lib/bigusbdac.pc: lib/bigusbdac.pc.in
	cp lib/bigusbdac.pc.in $@

tools: lib $(BINS)

bin/bigusbdac_ctl: frontend/sis/bigusbdac_ctl.c include/bigusbdac.h lib/libbigusbdac.so.0.1.0
	@mkdir -p bin
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ frontend/sis/bigusbdac_ctl.c -Llib -lbigusbdac -lm

# The PAL studio, on the SiS adapter or over the link (-l); needs libzvbi.
bin/bigusbdac_pal_tx: frontend/sis/bigusbdac_pal_tx.c \
		frontend/common/pal_nicam.h frontend/common/pal_teletext.h \
		include/pal_link.h \
		include/pal_conf.h include/conf.h include/bigusbdac.h \
		lib/libbigusbdac.so.0.1.0
	@mkdir -p bin
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ frontend/sis/bigusbdac_pal_tx.c \
		-Llib -lbigusbdac -lzvbi -lm -lpthread

setup:
	chmod +x scripts/setup/setup_device.sh
	./scripts/setup/setup_device.sh

install: all
	sudo install -d /usr/local/lib /usr/local/include /usr/local/lib/pkgconfig /usr/local/bin
	sudo cp udev/99-bigusbdac.rules /etc/udev/rules.d/99-bigusbdac.rules
	sudo udevadm control --reload-rules
	sudo cp -P lib/libbigusbdac.so* /usr/local/lib/
	sudo cp include/bigusbdac.h /usr/local/include/
	sudo sed 's|^prefix=.*|prefix=/usr/local|' lib/bigusbdac.pc.in | sudo tee /usr/local/lib/pkgconfig/bigusbdac.pc >/dev/null
	sudo ldconfig
	sudo install -m 0755 $(ALL_BINS) /usr/local/bin/

clean:
	rm -rf bin lib/*.so* lib/*.pc

# Link transmitters for the Intel, Radeon and GeForce VGA DACs.
INTEL_SRC := frontend/intel/pal_intel_tx.c frontend/intel/intel_kms.h \
	frontend/intel/intel_mmio.h frontend/intel/intel_dpll.h include/pal_link.h
intel: bin/pal_intel_tx
bin/pal_intel_tx: $(INTEL_SRC)
	@mkdir -p bin
	$(CC) $(CFLAGS) -o $@ frontend/intel/pal_intel_tx.c -lm

intel-static: bin/static/pal_intel_tx
bin/static/pal_intel_tx: $(INTEL_SRC)
	@mkdir -p bin/static
	$(CC) $(CFLAGS) -static -o $@ frontend/intel/pal_intel_tx.c -lm

RADEON_SRC := frontend/radeon/pal_radeon_tx.c frontend/radeon/radeon.c \
	frontend/radeon/radeon.h frontend/intel/intel_kms.h include/pal_link.h
radeon: bin/pal_radeon_tx
bin/pal_radeon_tx: $(RADEON_SRC)
	@mkdir -p bin
	$(CC) $(CFLAGS) -o $@ frontend/radeon/pal_radeon_tx.c \
		frontend/radeon/radeon.c -lm

radeon-static: bin/static/pal_radeon_tx
bin/static/pal_radeon_tx: $(RADEON_SRC)
	@mkdir -p bin/static
	$(CC) $(CFLAGS) -static -o $@ frontend/radeon/pal_radeon_tx.c \
		frontend/radeon/radeon.c -lm

NVIDIA_SRC := frontend/nvidia/pal_nvidia_tx.c frontend/nvidia/nvidia.c \
	frontend/nvidia/nvidia.h frontend/intel/intel_kms.h \
	include/pal_link.h include/pal_conf.h include/conf.h
nvidia: bin/pal_nvidia_tx
bin/pal_nvidia_tx: $(NVIDIA_SRC)
	@mkdir -p bin
	$(CC) $(CFLAGS) -o $@ frontend/nvidia/pal_nvidia_tx.c \
		frontend/nvidia/nvidia.c -lm

nvidia-static: bin/static/pal_nvidia_tx
bin/static/pal_nvidia_tx: $(NVIDIA_SRC)
	@mkdir -p bin/static
	$(CC) $(CFLAGS) -static -o $@ frontend/nvidia/pal_nvidia_tx.c \
		frontend/nvidia/nvidia.c -lm

# SSTV over the link.
SSTV_SRC := sstv/sstv_tx.c sstv/sstv_mod.c sstv/sstv_mod.h include/pal_link.h
sstv: bin/sstv_encode bin/sstv_tx
bin/sstv_encode: sstv/sstv_encode.c
	@mkdir -p bin
	$(CC) $(CFLAGS) -o $@ sstv/sstv_encode.c -lm
bin/sstv_tx: $(SSTV_SRC)
	@mkdir -p bin
	$(CC) $(CFLAGS) -o $@ sstv/sstv_tx.c sstv/sstv_mod.c -lm
