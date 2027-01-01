# VXT Brick, the app: one binary for MustardOS on the TrimUI Brick Pro.
#   make            cross-compile -> build/trimui/vxtbrick
#   make package    build/VXTBrick-mustardos.muxapp
#   make desktop    a build for this computer (needs SDL2's dev files); VX_WINDOWED=1 to run it
#
# Needs Rust with the aarch64-unknown-linux-gnu target, cmake, and
# `pip install ziglang==0.14.1 cargo-zigbuild`. Everything made here is in build/.

STRIP ?= llvm-strip
ZIG      ?= $(shell command -v zig 2>/dev/null || echo python3 -m ziglang)
GLIBC    := 2.28
ZTARGET  := aarch64-linux-gnu.$(GLIBC)
RTARGET  := aarch64-unknown-linux-gnu
CPU      := cortex_a53
# Not the extensions that a chip with these cores may lack.
RUSTCPU  := -C target-cpu=cortex-a53 -C target-feature=-aes,-sha2
APP      := vxtbrick
NAME     := VXTBrick
TARGET   := $(if $(CARGO_TARGET_DIR),$(CARGO_TARGET_DIR),../target)
SDL_INC  := third_party/SDL2-2.30.9-headers
BRICKIO  := $(addprefix lib/brickio/,usbaudio.c aring.c duplex.c tune.c kdrv.c midi.c perflog.c padnav.c uapanel.c \
              namepop.c gfx.c)
SRC      := src/main.c src/brick_input.c src/desk_input.c $(BRICKIO)
HDR      := vxt.h src/brick_input.h src/desk_input.h $(wildcard lib/brickio/*.h)
OBJ      := $(patsubst %.c,build/trimui/obj/%.o,$(notdir $(SRC)))
VPATH    := src lib/brickio
CFLAGS   ?= -O2
CFLAGS   += -std=gnu11 -Wall -Wextra -Wno-unused-parameter -Wno-missing-field-initializers -Isrc -Ilib/brickio
RUST     := $(shell find ../crates -name '*.rs' -o -name '*.cpp' -o -name '*.h' -o -name '*.inl' -o -name Cargo.toml)
VERSION  := $(shell cat VERSION)
CFLAGS   += -DVX_VERSION='"$(VERSION)"'
STAGE    := build/mux/$(NAME)

all: build/trimui/$(APP)

$(TARGET)/$(RTARGET)/release/libvxt_brick.a: $(RUST)
	cd .. && RUSTFLAGS="$(RUSTFLAGS) $(RUSTCPU)" cargo zigbuild --release --target $(RTARGET).$(GLIBC) -p vxt-brick

build/trimui/obj/%.o: %.c $(HDR) VERSION
	@mkdir -p build/trimui/obj
	$(ZIG) cc -target $(ZTARGET) -mcpu=$(CPU) $(CFLAGS) -I$(SDL_INC) -c $< -o $@

# $(APP).sym keeps the names, to read a profile.txt with. Linked against a stand-in libSDL2-2.0.so.0: the device's own SDL2 is loaded at run time
build/trimui/$(APP): $(OBJ) build/sdl2/libSDL2-2.0.so.0 $(TARGET)/$(RTARGET)/release/libvxt_brick.a
	$(ZIG) c++ -target $(ZTARGET) -mcpu=$(CPU) -o $@.sym $(OBJ) $(TARGET)/$(RTARGET)/release/libvxt_brick.a \
		build/sdl2/libSDL2-2.0.so.0 -lm -lpthread -ldl -lunwind -Wl,--allow-shlib-undefined
	$(STRIP) --strip-all -o $@ $@.sym

build/sdl2/libSDL2-2.0.so.0: tools/mksdlstub.py $(SRC)
	@mkdir -p build/sdl2
	python3 tools/mksdlstub.py build/sdl2/sdl2_stub.c $(SRC)
	$(ZIG) cc -target $(ZTARGET) -shared -Wl,-soname,libSDL2-2.0.so.0 -o $@ build/sdl2/sdl2_stub.c

$(TARGET)/release/libvxt_brick.a: $(RUST)
	cd .. && cargo build --release -p vxt-brick

desktop: build/desktop/$(APP)
build/desktop/$(APP): $(SRC) $(HDR) $(TARGET)/release/libvxt_brick.a
	@mkdir -p build/desktop
	$(CC) $(CFLAGS) $(shell sdl2-config --cflags | sed 's|-I\([^ ]*\)/SDL2|-I\1|') -o $@ $(SRC) \
		$(TARGET)/release/libvxt_brick.a $(shell sdl2-config --libs) -lstdc++ -lm -lpthread -ldl

# zip -FS: the archive ends up with just what is staged
package: build/trimui/$(APP)
	mkdir -p $(STAGE)/glyph $(STAGE)/os $(STAGE)/samples $(STAGE)/cards $(STAGE)/projects
	cp build/trimui/$(APP) package/launch.sh package/mux_launch.sh package/wake_screen.sh tools/sysinfo.sh \
		lib/brickio/kmod/*.ko ../LICENSE README.md VERSION $(STAGE)/
	cp package/glyph/$(APP).svg $(STAGE)/glyph/
	cp package/os.txt $(STAGE)/os/README.txt
	echo "WAV and AIFF files to import" > $(STAGE)/samples/README.txt
	echo "CompactFlash card images (.img)" > $(STAGE)/cards/README.txt
	echo "V-Synth projects: whole Name.prj folders" > $(STAGE)/projects/README.txt
	chmod +x $(STAGE)/*.sh $(STAGE)/$(APP)
	cd build/mux && zip -qrFS ../$(NAME)-mustardos.muxapp $(NAME)
	@echo "build/$(NAME)-mustardos.muxapp: copy it into ARCHIVE/ and install it from the Archive Manager"

.PHONY: all desktop package
