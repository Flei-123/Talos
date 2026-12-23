#!/bin/bash
# TALOS Build (§12.6). Kein CMake noetig.
set -e
cd "$(dirname "$0")"

MODE="${1:-release}"          # debug | release | checked
JOBS="${JOBS:-$(nproc)}"
OUT=build${TAL_OUT_SUFFIX:-}
mkdir -p $OUT/obj

# §5.1: -ffp-contract=off  (FMA-Kontraktion aus)
# §5.1: KEIN -ffast-math, KEIN -march=native, feste Baseline x86-64-v2 (SSE4.2)
CXX="${CXX:-g++}"
COMMON="-std=c++17 -Wall -Wextra -Wno-unused-parameter -ffp-contract=off -fno-math-errno -pthread"
# -MMD -MP: Header-Abhaengigkeiten mitschreiben. Ohne das wurde eine geaenderte
# PhysicsSettings.h NICHT neu uebersetzt -> verschiedene Uebersetzungseinheiten
# sahen unterschiedliche Struct-Layouts (stiller ODR-Bruch, falsche Messwerte).
DEPFLAGS="-MMD -MP"
case "$(uname -m)" in
  x86_64) ARCH="-march=x86-64-v2" ;;
  aarch64) ARCH="-march=armv8-a" ;;
  *) ARCH="" ;;
esac
AR="${AR:-ar}"
# WebAssembly (CXX=em++, together with TAL_LIB_ONLY=1): no host -march, no
# -pthread because shared memory would force cross-origin isolation on every page,
# and no exceptions (TALOS throws none) so hosts built without them can link it.
case "$(basename "$CXX")" in
  em++*) ARCH=""; COMMON="${COMMON% -pthread} -fno-exceptions"; AR=emar ;;
esac
DEFS="-DTAL_ENABLE_DETERMINISM_LOG -DTAL_PROFILE -DTAL_DEBUG_RENDERER"
case "$MODE" in
  debug)   FLAGS="-O0 -g -DTAL_ENABLE_ASSERTS" ;;
  checked) FLAGS="-O2 -g -DTAL_ENABLE_ASSERTS" ;;
  release) FLAGS="-O2" ;;
  # §12.4/S15: ThreadSanitizer. Faengt genau die Klasse Fehler, die A19 war
  # (Gelenke schlafender Bodies im selben Farbtopf -> gleichzeitiger Zugriff).
  tsan)    FLAGS="-O1 -g -fsanitize=thread -DTAL_ENABLE_ASSERTS"; CXX="${CXX:-g++}" ;;   # clang-14 hat hier keine TSan-Runtime, gcc-12 schon
  asan)    FLAGS="-O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -DTAL_ENABLE_ASSERTS" ;;
  scalar)  FLAGS="-O2 -DTAL_MATH_FORCE_SCALAR" ;;   # §5.1: skalarer Referenzpfad
  *) echo "Unbekannter Modus: $MODE"; exit 1 ;;
esac
[ -n "$TAL_EXTRA" ] && DEFS="$DEFS $TAL_EXTRA"

# TalViewer/Main.cpp ist ein eigenes Programm, nicht Teil der Bibliothek.
# TAL_LIB_ONLY=1: nur die statische Bibliothek (Tal + TalC) — der mingw-Cross-
# Build fuer Daidalos-Windows braucht genau das; UnitTests (sysconf/netdb) und
# der Viewer sind POSIX-only und wuerden den Cross-Build abbrechen lassen.
if [ -n "$TAL_LIB_ONLY" ]; then
  SRC=$(find Tal TalC -name '*.cpp' ! -name 'Main.cpp' ! -name 'Sample.c' | sort)
  # ConvexHullShape (Tal) benutzt ConvexHullBuilder (TalTools) - ohne ihn
  # linkt die Bibliothek erst beim ersten Hull-Aufruf des Kunden nicht mehr.
  SRC="$SRC TalTools/ConvexHullBuilder.cpp"
  TEST_SRC=""
else
  SRC=$(find Tal TalC TalTools TalViewer -name '*.cpp' ! -name 'Main.cpp' | sort)
  # Main.cpp der Werkzeuge werden separat zu eigenen Programmen gelinkt.
  TEST_SRC=$(find UnitTests -name '*.cpp' | sort)
fi

echo "TALOS build: mode=$MODE arch=$ARCH jobs=$JOBS"
# Modus-/Flag-Wechsel erzwingt vollen Neubau
STAMP="$OUT/obj/.buildflags"
SIG="$MODE|$COMMON|$ARCH|$FLAGS|$DEFS|$CXX"
if [ ! -f "$STAMP" ] || [ "$(cat "$STAMP")" != "$SIG" ]; then
  rm -f $OUT/obj/*.o $OUT/obj/*.d
  printf '%s' "$SIG" > "$STAMP"
fi
PIDS=""
OBJS=""
needs_build() {
  local f="$1" o="$2" d="${2%.o}.d"
  [ -f "$o" ] || return 0
  [ "$f" -nt "$o" ] && return 0
  [ "$0" -nt "$o" ] && return 0
  [ -f "$d" ] || return 0
  # Alle im .d gelisteten Header pruefen
  local h
  for h in $(sed -e 's/^[^:]*://' -e 's/\\//g' "$d" | tr ' ' '\n' | grep -v '^$'); do
    [ -f "$h" ] && [ "$h" -nt "$o" ] && return 0
  done
  return 1
}
compile() {
  local f="$1"
  local o="$OUT/obj/$(echo "$f" | tr '/' '_' | sed 's/\.cpp$/.o/')"
  OBJS="$OBJS $o"
  if needs_build "$f" "$o"; then
    ( $CXX $COMMON $DEPFLAGS $ARCH $FLAGS $DEFS -c "$f" -o "$o" ) &
    PIDS="$PIDS $!"
    while [ "$(jobs -rp | wc -l)" -ge "$JOBS" ]; do wait -n 2>/dev/null || true; done
  fi
}
for f in $SRC $TEST_SRC; do compile "$f"; done
FAIL=0
for p in $PIDS; do wait "$p" || FAIL=1; done
[ $FAIL -eq 1 ] && { echo "BUILD FEHLGESCHLAGEN"; exit 1; }

if [ -z "$TAL_LIB_ONLY" ]; then
$CXX $COMMON $ARCH $FLAGS $OBJS -o $OUT/test_talos -pthread
echo "-> $OUT/test_talos"
fi

# Samples/Framework/*.cpp und Samples/Samples*.cpp bilden EIN Programm
# (talsamples) — sie werden zusammengelinkt, nicht je einzeln.
SAMPLE_SUITE=$(ls Samples/Framework/*.cpp Samples/Samples*.cpp 2>/dev/null | sort)

# Samples + PerformanceTest + Viewer
if [ -z "$TAL_LIB_ONLY" ]; then
for s in Samples/Diag*.cpp Samples/Fuzz.cpp Samples/HashProbe.cpp Samples/RecordDemo.cpp PerformanceTest/*.cpp TalViewer/Main.cpp TalTools/Main.cpp; do
  [ -e "$s" ] || continue
  name=$(basename "$s" .cpp)
  [ "$s" = "TalViewer/Main.cpp" ] && name=talviewer
  [ "$s" = "TalTools/Main.cpp" ] && name=talasset
  LIB_OBJS=$(echo $OBJS | tr ' ' '\n' | grep -v 'UnitTests_' | tr '\n' ' ')
  $CXX $COMMON $ARCH $FLAGS $DEFS "$s" $LIB_OBJS -o "$OUT/$name" -pthread
  echo "-> $OUT/$name"
done
fi

# Sample-Suite (§18 S17): alle Sample-Dateien + Runner in EIN Binary
if [ -z "$TAL_LIB_ONLY" ] && [ -n "$SAMPLE_SUITE" ]; then
  LIB_OBJS=$(echo $OBJS | tr ' ' '\n' | grep -v 'UnitTests_' | tr '\n' ' ')
  $CXX $COMMON $ARCH $FLAGS $DEFS $SAMPLE_SUITE $LIB_OBJS -o "$OUT/talsamples" -pthread
  echo "-> $OUT/talsamples"
fi

# Statische Bibliothek (§12.6): alles ausser Tests, Samples und den Main.cpp
# der Werkzeuge. Das ist, was ein fremdes Projekt (Daidalos) einbindet - ohne
# sie muesste es die Objektdateien einzeln zusammensuchen und bei jedem neuen
# .cpp nachziehen.
LIB_OBJS=$(echo $OBJS | tr ' ' '\n' | grep -v 'UnitTests_' | grep -v 'TalC_Sample' | tr '\n' ' ')
rm -f $OUT/libtalos.a
"$AR" rcs $OUT/libtalos.a $LIB_OBJS
echo "-> $OUT/libtalos.a"

# §18 S24: Die C-API muss sich mit einem C-COMPILER uebersetzen lassen. Ein
# C++-Compiler auf talos.h beweist das NICHT — er akzeptiert deutlich mehr.
# -pedantic ist Absicht: genau daran scheitert C++-Syntax, die sich einschleicht.
if [ -z "$TAL_LIB_ONLY" ] && [ -e TalC/Sample.c ]; then
  CC="${CC:-gcc}"
  LIB_OBJS=$(echo $OBJS | tr ' ' '\n' | grep -v 'UnitTests_' | tr '\n' ' ')
  $CC -std=c11 -Wall -Wextra -pedantic -O2 -c TalC/Sample.c -o $OUT/obj/TalC_Sample.o
  $CXX $COMMON $ARCH $FLAGS $OUT/obj/TalC_Sample.o $LIB_OBJS -o "$OUT/talc_sample" -pthread
  echo "-> $OUT/talc_sample"
fi
echo "BUILD OK"
