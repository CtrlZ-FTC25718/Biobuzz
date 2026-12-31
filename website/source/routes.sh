#!/bin/bash
# Samples the paths, poses and settings of the autos from the compiled code into data/routes.json.
# Build the app first (./gradlew :TeamCode:assembleDebug), and set JAVA_HOME to JDK 17 or newer. Usage: routes.sh <empty work folder>
set -e; S=$(cd "$(dirname "$0")" && pwd); W=$(cd "$1" && pwd); B=$S/../../TeamCode/build/intermediates/javac/debug
m() { cygpath -m "$1" 2>/dev/null || echo "$1"; }; SEP=:; command -v cygpath >/dev/null && SEP=";"
CP=$(m "$(find "$B" -type d -path '*/classes' | head -1)")
while read -r j; do CP="$CP$SEP$(m "$j")"; done < <(find "${GRADLE_USER_HOME:-$HOME/.gradle}/caches" \( -path '*/transforms*/jars/classes.jar' -o -path '*/modules-2/*pedropathing*.jar' -o -path '*/modules-2/*kotlin-stdlib*.jar' \) ! -name '*-sources.jar')
for j in "${ANDROID_HOME:-$LOCALAPPDATA/Android/Sdk}"/platforms/*/android.jar; do CP="$CP$SEP$(m "$j")"; done
printf -- '-cp "%s"\n' "$CP" > "$W/cp.txt"
"$JAVA_HOME/bin/javac" "@$(m "$W/cp.txt")" -d "$(m "$W")" "$(m "$S/Sample.java")"
printf -- '-cp "%s%s%s"\n' "$(m "$W")" "$SEP" "$CP" > "$W/cp.txt"
"$JAVA_HOME/bin/java" "@$(m "$W/cp.txt")" Sample "$(m "$W/routes.json")"
cp "$W/routes.json" "$S/data/routes.json"
