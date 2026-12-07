#!/bin/bash
# Compiles the game, gym and trainer into dist/Bot-Racing.jar (Java 17, no external libraries).
set -euo pipefail
cd "$(dirname "$0")"
source ./java-env.sh
rm -rf build/classes
mkdir -p build/classes dist
"$BOT_JAVAC" --release 17 -Xlint:all -Werror -d build/classes $(find src -name '*.java')
mkdir -p build/classes/tracks
cp resources/tracks/*.track build/classes/tracks/
cp resources/driver-guide.md build/classes/
# Write to a temp file and move it into place, so a game or training run that is using the
# old jar keeps a complete file instead of one being rewritten underneath it.
"$BOT_JAR" --create --file dist/Bot-Racing.jar.tmp --main-class botracing.game.Main -C build/classes .
mv -f dist/Bot-Racing.jar.tmp dist/Bot-Racing.jar
echo "Built dist/Bot-Racing.jar (Java 17)"
