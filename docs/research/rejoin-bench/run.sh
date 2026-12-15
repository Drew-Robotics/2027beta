#!/bin/bash
# usage: run.sh <dir-with-lib-jars> <dir-with-natives> [reps] [N,N,...]
# lib: wpimath-java, wpiutil-java, wpiunits-java, telemetry-java, tunables-java (all
# 2027.0.0-alpha-8-210-gafecc1194), ejml 0.44.0, quickbuf-runtime 1.4.
# natives: libwpimath, libwpimathjni, libwpiutil, libwpiutiljni, libtelemetry, libtunables from
# the same build's -cpp zip for the platform (osxuniversal or linuxsystemcore).
set -e
LIB="$1"; NAT="$2"; shift 2
HERE="$(cd "$(dirname "$0")" && pwd)"
CP=$(ls "$LIB"/*.jar | tr '\n' ':')
OUT=$(mktemp -d)
javac --release 25 -cp "$CP" -d "$OUT" "$HERE"/RejoinBench.java "$HERE"/SplineBench.java
java --enable-native-access=ALL-UNNAMED -cp "$OUT:$CP" -Djava.library.path="$NAT" RejoinBench "$@"
java --enable-native-access=ALL-UNNAMED -cp "$OUT:$CP" -Djava.library.path="$NAT" SplineBench
rm -rf "$OUT"
