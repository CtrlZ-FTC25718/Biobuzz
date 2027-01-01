#!/bin/bash
# Writes the Javadoc of the team's classes into site/javadoc, in the colors of the site.
# Build the app first (./gradlew :TeamCode:assembleDebug), and set JAVA_HOME to JDK 17. Usage: javadoc.sh <empty work folder>
set -e; S=$(cd "$(dirname "$0")" && pwd); W=$(cd "$1" && pwd); R=$S/../../TeamCode; O=$S/../site/javadoc
m() { cygpath -m "$1" 2>/dev/null || echo "$1"; }; SEP=:; command -v cygpath >/dev/null && SEP=";"
CP=$(m "$(find "$R/build/intermediates/javac/debug" -type d -path '*/classes' | head -1)")
while read -r j; do CP="$CP$SEP$(m "$j")"; done < <(find "${GRADLE_USER_HOME:-$HOME/.gradle}/caches" \( -path '*/transforms*/jars/classes.jar' -o -path '*/modules-2/*pedropathing*.jar' -o -path '*/modules-2/*acmerobotics*.jar' -o -path '*/modules-2/*kotlin-stdlib*.jar' \) ! -name '*-sources.jar')
for j in "${ANDROID_HOME:-$LOCALAPPDATA/Android/Sdk}"/platforms/*/android.jar; do CP="$CP$SEP$(m "$j")"; done
{ printf -- '-cp "%s"\n' "$CP"; find "$R/src/main/java" -name '*.java' ! -path '*/procedures/*' ! -name Tuning.java ! -name SimpleOpModeNew.java | sort | while read -r f; do echo "\"$(m "$f")\""; done; } > "$W/args.txt"
# Broken links and wrong tags stop it, missing comments do not
"$JAVA_HOME/bin/javadoc" -quiet -package -notimestamp -encoding UTF-8 -Xdoclint:all,-missing -Xwerror -windowtitle "CTRL+Z robot code" -doctitle "CTRL+Z 25718 robot code" \
  --add-stylesheet "$(m "$S/javadoc.css")" -d "$(m "$W/out")" "@$(m "$W/args.txt")"
sed -i '/dejavu.css/d' "$W/out/stylesheet.css" # A font that it does not come with
sed -i '/^ *search\.focus()\[0\]/d' "$W/out/search.js" # The search box would take the keyboard away from the page around it
for f in COPYRIGHT LICENSE; do mv "$W/out/legal/$f" "$W/out/legal/$f.txt"; done; rm "$W/out/element-list" # Files without an ending can't be published
rm -rf "$O"; cp -r "$W/out" "$O"; echo "$(find "$O" -type f | wc -l) files"
