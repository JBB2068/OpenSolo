#!/bin/sh
# Build the Artoo STM32 firmware the way artoo/Tupfile does, without tup.
# Needs arm-none-eabi-gcc and python3 with Pillow. Newer gcc versions warn about the generated MAVLink
# code, so pass for example:
#   EXTRA_CPPFLAGS='-Wno-address-of-packed-member -Wno-ignored-qualifiers -Wno-implicit-fallthrough'
# usage: build-without-tup.sh [tag] [outdir]
#   copies this artoo tree to ~/artoo-build-<tag>, builds there, copies artoo-<tag>.bin/.elf to outdir
TAG=${1:-test}
SRC="$(cd "$(dirname "$0")/.." && pwd)"
OUT=${2:-$HOME/artoo-build-out}
W=$HOME/artoo-build-$TAG
rm -rf "$W"; mkdir -p "$W" "$OUT"
cp -r "$SRC/." "$W/"
cd "$W" || exit 1
rm -rf obj; mkdir obj
P=arm-none-eabi
CXXFLAGS="-std=c++11 -Wextra -Wshadow -Wredundant-decls -Weffc++ -fno-common -ffunction-sections -fdata-sections -ffast-math -fno-exceptions -fno-threadsafe-statics -fno-rtti"
CPPFLAGS="-Os -ggdb -Wall -Werror -Wundef -DMAVLINK_COMM_NUM_BUFFERS=1 $EXTRA_CPPFLAGS"
ARCH="-mthumb -mcpu=cortex-m3 -msoft-float"
# assetgen.py is Python 2; this build host has only Python 3, so port the work copy on the fly
sed -i 's/\r$//' tools/assetgen.py git_describe_tag
sed -i -e 's/^import sys, datetime, os, ConfigParser/import sys, datetime, os, configparser as ConfigParser/' \
       -e 's/^from cStringIO import StringIO/from io import StringIO/' \
       -e 's/glyphs = map(chr, \(.*\))$/glyphs = list(map(chr, \1))/' \
       -e 's/^\( *\)print \(.*\)$/\1print(\2)/' \
       -e 's/w, h = font.getsize(g)/w, h = font.getbbox(g)[2:4]/' tools/assetgen.py
python3 tools/assetgen.py resources/assets.cfg src > /tmp/assetgen.log 2>&1 || { echo "assetgen failed"; tail -5 /tmp/assetgen.log; exit 1; }
fail=0
for f in src/*.cpp src/stm32/*.cpp; do
    b=$(basename "$f" .cpp)
    $P-g++ $CXXFLAGS $CPPFLAGS $ARCH -c "$f" -o obj/$b.o 2> obj/$b.err || { echo "== $f"; head -c 3000 obj/$b.err; fail=1; }
done
[ $fail = 0 ] || exit 1
vers=${ARTOO_VERSION:-$(cd "$SRC" && ./git_describe_tag 2>/dev/null || echo unknown)}
printf '#include "src/version.h"\nconst char* Version::str() {return "%s";}\n' "$vers" | $P-g++ $CXXFLAGS $CPPFLAGS $ARCH -x c++ -c - -o obj/version.o
$P-gcc --static --specs=nano.specs -nostartfiles -u _printf_float -lnosys -L. -Tsrc/ldscript.ld \
    -Wl,-Map=artoo.map,--cref,--gc-sections,-u,IVT $ARCH obj/*.o \
    -Wl,--start-group -lc -lm -lgcc -lnosys -Wl,--end-group -o artoo.elf || exit 1
$P-objcopy -O binary artoo.elf artoo.bin
$P-size artoo.elf
cp artoo.elf artoo.bin "$OUT/" && mv "$OUT/artoo.bin" "$OUT/artoo-$TAG.bin" && mv "$OUT/artoo.elf" "$OUT/artoo-$TAG.elf"
grep -E 'FLASH|RAM|rom|ram' src/ldscript.ld | head -5
echo "BUILT $TAG version=$vers"
