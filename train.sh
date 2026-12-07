#!/bin/bash
# AI training loop: an OpenAI model writes and revises rival drivers. Try: ./train.sh --help
# The API key comes from OPENAI_API_KEY or --key-file PATH and is never printed or stored.
set -euo pipefail
cd "$(dirname "$0")"
source ./java-env.sh
if [ ! -f dist/Bot-Racing.jar ] || [ -n "$(find src resources -newer dist/Bot-Racing.jar -print -quit)" ]; then
  ./build.sh >/dev/null
fi
exec "$BOT_JAVA" -Djava.awt.headless=true -Dbotracing.home="$PWD" -cp dist/Bot-Racing.jar botracing.train.Trainer "$@"
