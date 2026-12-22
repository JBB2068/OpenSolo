#!/bin/sh
#
# Build the Artoo STM32 firmware the way artoo/Tupfile does, for hosts without tup.
#
# Needs arm-none-eabi-gcc and Python 2 or 3 with Pillow 2.6 or later.
#
# usage: scripts/build-without-tup.sh [tag] [outdir]
#   Copies this artoo tree to ~/artoo-build-<tag>, builds there, and copies
#   artoo-<tag>.bin and artoo-<tag>.elf to outdir (default ~/artoo-build-out).
#
# Environment:
#   ARTOO_VERSION   version string built into the firmware (default: git describe --tags).
#                   checkArtooAndUpdate.py flashes /firmware/artoo_<version>.bin only when
#                   <version> differs from what the STM32 reports, so keep the two the same.
#   PYTHON          Python interpreter for assetgen.py (default: python3, else python).
#
# gcc 9 and later warn about the generated MAVLink headers (packed members, casts,
# switch fallthrough); those warnings are turned off here, as in ArduPilot's build.

TAG=${1:-test}
SRC="$(cd "$(dirname "$0")/.." && pwd)"
OUT=${2:-$HOME/artoo-build-out}
W=$HOME/artoo-build-$TAG
P=arm-none-eabi
PYTHON=${PYTHON:-$(command -v python3 || command -v python)}

CXXFLAGS="-std=c++11 -Wextra -Wshadow -Wredundant-decls -Weffc++ -fno-common -ffunction-sections -fdata-sections -ffast-math -fno-exceptions -fno-threadsafe-statics -fno-rtti"
CPPFLAGS="-Os -ggdb -Wall -Werror -Wundef -DMAVLINK_COMM_NUM_BUFFERS=1"
CPPFLAGS="$CPPFLAGS -Wno-address-of-packed-member -Wno-ignored-qualifiers -Wno-implicit-fallthrough"
ARCH="-mthumb -mcpu=cortex-m3 -msoft-float"

rm -rf "$W"
mkdir -p "$W/obj" "$OUT" || exit 1
cp -r "$SRC/." "$W/"
cd "$W" || exit 1

"$PYTHON" tools/assetgen.py resources/assets.cfg src > obj/assetgen.log 2>&1 ||
    { echo "assetgen failed:"; tail -n 5 obj/assetgen.log; exit 1; }

fail=0
for f in src/*.cpp src/stm32/*.cpp; do
    b=$(basename "$f" .cpp)
    $P-g++ $CXXFLAGS $CPPFLAGS $ARCH -c "$f" -o "obj/$b.o" 2> "obj/$b.err" ||
        { echo "== $f"; head -c 3000 "obj/$b.err"; fail=1; }
done
[ $fail = 0 ] || exit 1

vers=${ARTOO_VERSION:-$(git -C "$SRC" describe --tags 2>/dev/null || echo unknown)}
printf '#include "src/version.h"\nconst char* Version::str() {return "%s";}\n' "$vers" |
    $P-g++ $CXXFLAGS $CPPFLAGS $ARCH -x c++ -c - -o obj/version.o || exit 1

$P-gcc --static --specs=nano.specs -nostartfiles -u _printf_float -lnosys -L. -Tsrc/ldscript.ld \
    -Wl,-Map=artoo.map,--cref,--gc-sections,-u,IVT $ARCH obj/*.o \
    -Wl,--start-group -lc -lm -lgcc -lnosys -Wl,--end-group -o artoo.elf || exit 1
$P-objcopy -O binary artoo.elf artoo.bin || exit 1

$P-size artoo.elf
cp artoo.elf "$OUT/artoo-$TAG.elf"
cp artoo.bin "$OUT/artoo-$TAG.bin"
echo "built $OUT/artoo-$TAG.bin, version $vers, $(wc -c < artoo.bin) bytes (flash for code: 254 KiB)"
