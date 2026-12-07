#!/bin/bash
# Headless gym: solo suite runs, bot-vs-bot races and the validation gate. Try: ./gym.sh help
set -euo pipefail
cd "$(dirname "$0")"
source ./java-env.sh
if [ ! -f dist/Bot-Racing.jar ] || [ -n "$(find src resources -newer dist/Bot-Racing.jar -print -quit)" ]; then
  ./build.sh >/dev/null
fi
exec "$BOT_JAVA" -Djava.awt.headless=true -Dbotracing.home="$PWD" -cp dist/Bot-Racing.jar botracing.gym.Gym "$@"
