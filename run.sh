#!/bin/bash
# Opens the playable game. Trained rivals are read from ./drivers.
set -euo pipefail
cd "$(dirname "$0")"
source ./java-env.sh
if [ ! -f dist/Bot-Racing.jar ] || [ -n "$(find src resources -newer dist/Bot-Racing.jar -print -quit)" ]; then
  ./build.sh
fi
exec "$BOT_JAVA" -Dapple.awt.application.name="Bot Racing" -Dbotracing.home="$PWD" -cp dist/Bot-Racing.jar botracing.game.Main "$@"
