#!/bin/bash
# TALOS CI (§18 S15: "CI gruen auf MSVC/Clang/GCC x x64/ARM64 x Debug/Release/Checked,
# TSan sauber"). Was auf DIESER Maschine (x86-64, Linux, gcc-12 + clang-14)
# davon pruefbar ist, prueft dieses Skript vollstaendig; was nicht pruefbar ist,
# steht als Abweichung in Docs/ABWEICHUNGEN.md (A24) und wird hier NICHT still
# uebersprungen, sondern am Ende ausdruecklich als "nicht abgedeckt" gemeldet.
#
#   ./ci.sh              volle Matrix (dauert ~10-15 Minuten)
#   ./ci.sh quick        nur gcc release + skalar + Perf-Check
#   ./ci.sh perf-update  Perf-Baseline neu schreiben (nach bewussten Aenderungen)
set -u
cd "$(dirname "$0")"

MODE="${1:-full}"
FAIL=0
SUMMARY=""

note()  { SUMMARY="${SUMMARY}$1\n"; }
step()  { echo; echo "=============================================================="; echo "  $*"; echo "=============================================================="; }

# build <suffix> <mode> [CXX] [extra]
build() {
	local suffix="$1" mode="$2" cxx="${3:-g++}" extra="${4:-}"
	step "BUILD $mode  ($cxx${extra:+, $extra})  -> build${suffix}"
	if CXX="$cxx" TAL_OUT_SUFFIX="$suffix" TAL_EXTRA="$extra" ./build.sh "$mode" > "/tmp/talos_ci_build${suffix}.log" 2>&1; then
		echo "  ok"
		return 0
	fi
	echo "  FEHLGESCHLAGEN — siehe /tmp/talos_ci_build${suffix}.log"
	tail -20 "/tmp/talos_ci_build${suffix}.log"
	FAIL=1
	note "BUILD $mode ($cxx): FEHLGESCHLAGEN"
	return 1
}

# tests <suffix> <label> [launcher...]
tests() {
	local suffix="$1" label="$2"; shift 2
	step "TESTS $label"
	if "$@" "./build${suffix}/test_talos" > "/tmp/talos_ci_test${suffix}.log" 2>&1; then
		tail -3 "/tmp/talos_ci_test${suffix}.log" | head -2
		note "TESTS $label: gruen"
	else
		echo "  FEHLER:"
		grep -E "FEHLER|WARNING: ThreadSanitizer|runtime error|ERROR: AddressSanitizer" "/tmp/talos_ci_test${suffix}.log" | head -20
		tail -3 "/tmp/talos_ci_test${suffix}.log"
		FAIL=1
		note "TESTS $label: FEHLER"
	fi
}

# ---------------------------------------------------------------- 1. gcc release
build "" release g++ || true
tests "" "gcc release"

# ---------------------------------------------------------------- 2. Perf-Regression
step "PERF-REGRESSION gegen PerformanceTest/baseline_ci.txt"
if [ "$MODE" = "perf-update" ]; then
	./build/Benchmark --write PerformanceTest/baseline_ci.txt --ticks 60 --warmup 10 --reps 2 --threads 1
	note "PERF: Baseline neu geschrieben"
elif [ -f PerformanceTest/baseline_ci.txt ]; then
	if ./build/Benchmark --check PerformanceTest/baseline_ci.txt --tol 0.30; then
		note "PERF: keine Regression"
	else
		FAIL=1
		note "PERF: REGRESSION (Zeit ueber Toleranz oder State-Hash veraendert)"
	fi
else
	echo "  keine Baseline vorhanden — mit './ci.sh perf-update' anlegen"
	note "PERF: keine Baseline (uebersprungen)"
fi

# ---------------------------------------------------------------- 3. Fuzzing
step "FUZZING (Samples/Fuzz.cpp)"
FUZZ_SEEDS="${FUZZ_SEEDS:-40}"
if [ "$MODE" = "quick" ]; then FUZZ_SEEDS=10; fi
if ./build/Fuzz "$FUZZ_SEEDS" > /tmp/talos_ci_fuzz.log 2>&1; then
	tail -2 /tmp/talos_ci_fuzz.log
	note "FUZZ ($FUZZ_SEEDS Seeds): sauber"
else
	grep -E "FEHLER" /tmp/talos_ci_fuzz.log | head -10
	tail -2 /tmp/talos_ci_fuzz.log
	FAIL=1
	note "FUZZ ($FUZZ_SEEDS Seeds): INVARIANTE VERLETZT"
fi

# ---------------------------------------------------------------- 3b. Viewer (S16)
step "VIEWER: Aufzeichnung + Abnahme (rueckwaerts abspielbar)"
REC=/tmp/talos_ci_session.talrec
if ./build/RecordDemo "$REC" 120 > /tmp/talos_ci_record.log 2>&1 && ./build/talviewer --verify "$REC" > /tmp/talos_ci_viewer.log 2>&1; then
	tail -1 /tmp/talos_ci_record.log
	grep -E "vorwaerts|Zufallszugriff|ABNAHME" /tmp/talos_ci_viewer.log
	note "VIEWER: Abnahme bestanden"
else
	tail -5 /tmp/talos_ci_viewer.log
	FAIL=1
	note "VIEWER: ABNAHME FEHLGESCHLAGEN"
fi
# Standbild rendern — faengt Fehler, die nur beim Zeichnen auftreten.
if ./build/talviewer --shot "$REC" 60 /tmp/talos_ci_frame.ppm --width 320 --height 200 --solid > /tmp/talos_ci_shot.log 2>&1; then
	head -1 /tmp/talos_ci_shot.log
	note "VIEWER: Standbild gerendert"
else
	FAIL=1
	note "VIEWER: Standbild FEHLGESCHLAGEN"
fi
rm -f "$REC" /tmp/talos_ci_frame.ppm

# ---------------------------------------------------------------- 3c. Samples (S17)
step "SAMPLES: alle headless mit Determinismus- und Rollback-Pruefung"
if ./build/talsamples --all > /tmp/talos_ci_samples.log 2>&1; then
	tail -2 /tmp/talos_ci_samples.log
	grep -c "ohne Rollback" /tmp/talos_ci_samples.log | while read n; do
		[ "$n" != "0" ] && echo "  Hinweis: $n Sample(s) ohne Rollback-Pruefung (bekannte Abweichung, siehe Ausgabe)"
	done
	note "SAMPLES: alle gruen"
else
	grep "FEHLER" /tmp/talos_ci_samples.log | head -10
	tail -2 /tmp/talos_ci_samples.log
	FAIL=1
	note "SAMPLES: FEHLER"
fi

# ---------------------------------------------------------------- 3d. Asset-Pipeline (S18/S19)
step "ASSETS: Pipeline und Validierung"
if ./build/talasset --demo > /tmp/talos_ci_asset.log 2>&1; then
	grep -E "Huellen|Cache:" /tmp/talos_ci_asset.log | tail -3
	note "ASSETS: Pipeline gruen"
else
	tail -10 /tmp/talos_ci_asset.log
	FAIL=1
	note "ASSETS: FEHLER"
fi

# ---------------------------------------------------------------- 3e. C-API (S24)
# Zwei getrennte Fragen: (1) Ist talos.h WIRKLICH C? (2) Tut die Schicht, was
# sie verspricht? Ein C++-Compiler beantwortet Frage 1 NICHT — er akzeptiert
# deutlich mehr als C.
step "C-API: Header als reines C uebersetzen (§15.1)"
if gcc -std=c11 -Wall -Wextra -pedantic -Werror -fsyntax-only -x c TalC/talos.h 2> /tmp/talos_ci_capi_header.log; then
	echo "  gcc -std=c11 -pedantic -Werror: sauber"
	note "C-API Header (reines C11): sauber"
else
	head -20 /tmp/talos_ci_capi_header.log
	FAIL=1
	note "C-API Header: FEHLER"
fi

step "C-API: Beispielprogramm (von C aus gebaut und gelaufen)"
if ./build/talc_sample > /tmp/talos_ci_capi.log 2>&1; then
	grep -E "Version|Rollback|Fehlerbehandlung|Tuch" /tmp/talos_ci_capi.log
	note "C-API Sample: bestanden"
else
	tail -10 /tmp/talos_ci_capi.log
	FAIL=1
	note "C-API Sample: FEHLER"
fi

# ---------------------------------------------------------------- 3f. Double-Precision (S25)
# §13.2/Z9: derselbe Code mit TAL_DOUBLE_PRECISION. Getestet wird nicht nur,
# dass er UEBERSETZT, sondern dass er dieselbe Testsuite besteht — inklusive
# der Praezisionstests, die im Double-Modus SCHAERFERE Grenzen erwarten.
build _double release g++ "-DTAL_DOUBLE_PRECISION" || true
tests _double "Double-Precision (TAL_DOUBLE_PRECISION)"

step "SAMPLES im Double-Modus"
if ./build_double/talsamples --all > /tmp/talos_ci_samples_double.log 2>&1; then
	tail -2 /tmp/talos_ci_samples_double.log
	note "SAMPLES (double): alle gruen"
else
	grep "FEHLER" /tmp/talos_ci_samples_double.log | head -10
	FAIL=1
	note "SAMPLES (double): FEHLER"
fi

# ---------------------------------------------------------------- 4. skalarer Pfad
build _scalar scalar g++ || true
tests _scalar "skalarer Mathe-Pfad (TAL_MATH_FORCE_SCALAR)"

step "SIMD vs. SKALAR auf Systemebene (Samples/HashProbe)"
H_SSE=$(./build/HashProbe 300 2>/dev/null | grep '^HASH' | awk '{print $2}')
H_SCA=$(./build_scalar/HashProbe 300 2>/dev/null | grep '^HASH' | awk '{print $2}')
echo "  SSE    $H_SSE"
echo "  skalar $H_SCA"
if [ -n "$H_SSE" ] && [ "$H_SSE" = "$H_SCA" ]; then
	note "SIMD == SKALAR: bit-identisch ($H_SSE)"
else
	FAIL=1
	note "SIMD != SKALAR: $H_SSE vs $H_SCA — §5.1 verletzt"
fi

if [ "$MODE" = "quick" ]; then
	echo; echo "=============================================================="
	echo "  ZUSAMMENFASSUNG (quick)"; echo "=============================================================="
	printf "%b" "$SUMMARY"
	exit $FAIL
fi

# ---------------------------------------------------------------- 5. debug / checked
build _debug debug g++ || true
tests _debug "gcc debug (Asserts an)"
build _checked checked g++ || true
tests _checked "gcc checked"

# ---------------------------------------------------------------- 6. clang
if command -v clang++ > /dev/null 2>&1; then
	# clang vektorisiert Reduktionen anders als gcc. §5.1 verlangt eine feste
	# Auswertungsreihenfolge, deshalb laeuft der Determinismus-Vergleich mit
	# abgeschalteter Auto-Vektorisierung (siehe A24).
	build _clang release clang++ "-fno-vectorize -fno-slp-vectorize" || true
	tests _clang "clang release"
	H_CLANG=$(./build_clang/HashProbe 300 2>/dev/null | grep '^HASH' | awk '{print $2}')
	step "COMPILER-KREUZPROBE gcc vs clang"
	echo "  gcc   $H_SSE"
	echo "  clang $H_CLANG"
	if [ "$H_SSE" = "$H_CLANG" ]; then
		note "gcc == clang: bit-identisch"
	else
		note "gcc != clang: $H_SSE vs $H_CLANG — siehe A24 (kein harter Fehler)"
	fi
else
	note "clang: nicht installiert (uebersprungen)"
fi

# ---------------------------------------------------------------- 7. Sanitizer
# TSan braucht g++ (clang-14 hat auf diesem Server keine TSan-Runtime) und
# ASLR aus (`setarch -R`), sonst "FATAL: unexpected memory mapping".
build _tsan tsan g++ || true
tests _tsan "ThreadSanitizer" setarch -R
if grep -q "WARNING: ThreadSanitizer" /tmp/talos_ci_test_tsan.log 2>/dev/null; then
	FAIL=1
	note "TSan: DATENRENNEN gemeldet"
else
	note "TSan: 0 Warnungen"
fi

build _asan asan g++ || true
tests _asan "AddressSanitizer + UBSan"
if grep -qE "ERROR: AddressSanitizer|runtime error" /tmp/talos_ci_test_asan.log 2>/dev/null; then
	FAIL=1
	note "ASan/UBSan: Report vorhanden"
else
	note "ASan/UBSan: 0 Reports"
fi

# ---------------------------------------------------------------- Aufraeumen
# Die Sanitizer-Builds sind gross (ASan ~450 MB, TSan ~130 MB). Auf einem
# 20-GB-Server laeuft die Platte sonst waehrend der Matrix voll — genau das ist
# beim ersten CI-Lauf passiert (Linker: "No space left on device").
if [ "${TALOS_CI_KEEP:-0}" != "1" ]; then
	rm -rf build_asan build_tsan build_debug build_checked
	note "Aufgeraeumt: build_asan, build_tsan, build_debug, build_checked (TALOS_CI_KEEP=1 behaelt sie)"
fi

# ---------------------------------------------------------------- Zusammenfassung
echo; echo "=============================================================="
echo "  ZUSAMMENFASSUNG"
echo "=============================================================="
printf "%b" "$SUMMARY"
echo "NICHT ABGEDECKT (A24): MSVC, ARM64 — auf diesem Server nicht vorhanden."
echo
if [ $FAIL -eq 0 ]; then echo "CI GRUEN"; else echo "CI ROT"; fi
exit $FAIL
