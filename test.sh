#!/bin/bash
# Headless verification: determinism, contract, lap gates, gym, validation gate, mock training, renders.
set -euo pipefail
cd "$(dirname "$0")"
source ./java-env.sh
./build.sh
rm -rf build/tests
mkdir -p build/tests
"$BOT_JAVAC" --release 17 -Xlint:all -Werror -cp build/classes -d build/tests $(find test -name '*.java')
TMP="${TMPDIR:-/tmp}"
"$BOT_JAVA" -Djava.awt.headless=true -Djava.io.tmpdir="$TMP" -Dbotracing.home="$PWD" -cp build/classes:build/tests botracing.AllTests "$@"
