#!/bin/bash
# Prefer the known local JDK 17; otherwise accept a caller-supplied or installed JDK.
if [ -x /Library/Java/JavaVirtualMachines/zulu-17.jdk/Contents/Home/bin/javac ]; then
  BOT_JAVA_HOME=/Library/Java/JavaVirtualMachines/zulu-17.jdk/Contents/Home
elif [ -n "${JAVA_HOME:-}" ] && [ -x "$JAVA_HOME/bin/javac" ]; then
  BOT_JAVA_HOME="$JAVA_HOME"
elif [ -x /usr/libexec/java_home ]; then
  BOT_JAVA_HOME="$(/usr/libexec/java_home -v 17 2>/dev/null || /usr/libexec/java_home)"
else
  BOT_JAVA_HOME=""
fi
if [ -n "$BOT_JAVA_HOME" ]; then
  BOT_JAVA="$BOT_JAVA_HOME/bin/java"
  BOT_JAVAC="$BOT_JAVA_HOME/bin/javac"
  BOT_JAR="$BOT_JAVA_HOME/bin/jar"
else
  BOT_JAVA=java
  BOT_JAVAC=javac
  BOT_JAR=jar
fi
