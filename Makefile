# ドリームキャスト 揺れもの (マント) サンプル (DreamSDK / KallistiOS)

TARGET = dc_hero.elf
OBJS = src/main.o src/model.o src/cape.o src/render.o src/hud.o romdisk.o
KOS_ROMDISK_DIR = romdisk

KOS_CFLAGS += -Wall -Wextra -O3 -ffast-math -Isrc

.PHONY: all cdi run clean
.DELETE_ON_ERROR:
all: $(TARGET)

include $(KOS_BASE)/Makefile.rules

$(filter src/%,$(OBJS)): $(wildcard src/*.h) Makefile
romdisk.img: $(wildcard romdisk/*)

$(TARGET): $(OBJS)
	kos-cc -o $@ $(OBJS) -lm

run: $(TARGET)
	$(KOS_LOADER) $(TARGET)

# DreamSDK の同梱ツールで、CD-R に焼ける / エミュレーターで開けるイメージを作る
DISC_TOOLS = /opt/dreamsdk/tools/bdreams/tools
cdi: dc_hero.cdi

build/disc/1ST_READ.BIN: $(TARGET)
	mkdir -p build/disc
	kos-objcopy -R .stack -O binary $< build/dc_hero.bin
	$(KOS_BASE)/utils/scramble/scramble build/dc_hero.bin $@

build/IP.BIN: Makefile
	mkdir -p build
	$(KOS_BASE)/utils/makeip/makeip -f -g "DC HERO" -b 1ST_READ.BIN $@

dc_hero.cdi: build/disc/1ST_READ.BIN build/IP.BIN
	$(DISC_TOOLS)/mkisofs -C 0,11702 -V DC_HERO -G build/IP.BIN -o build/disc.iso build/disc
	$(DISC_TOOLS)/cdi4dc build/disc.iso $@

clean:
	-rm -f $(OBJS) $(TARGET) dc_hero.cdi romdisk.img
	-rm -rf build/disc build/disc.iso build/IP.BIN build/dc_hero.bin
