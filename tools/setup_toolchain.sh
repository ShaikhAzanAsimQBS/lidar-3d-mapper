#!/usr/bin/env bash
# Portable Android build toolchain (no admin): JDK17 + Android SDK + Gradle into the user profile.
set -e
U="$USERPROFILE"
DL="$U/android-dev/downloads"; mkdir -p "$DL"
JDK_DIR="$U/android-dev/jdk17"
SDK="$LOCALAPPDATA/Android/Sdk"
GRADLE_DIR="$U/android-dev/gradle-8.9"
fetch(){ [ -s "$DL/$2" ] || curl -fL --retry 3 -o "$DL/$2" "$1"; }

if [ ! -x "$JDK_DIR/bin/java.exe" ]; then
  fetch "https://api.adoptium.net/v3/binary/latest/17/ga/windows/x64/jdk/hotspot/normal/eclipse" jdk17.zip
  rm -rf "$U/android-dev/jdk_tmp"; mkdir -p "$U/android-dev/jdk_tmp"
  unzip -q "$DL/jdk17.zip" -d "$U/android-dev/jdk_tmp"
  mv "$U/android-dev/jdk_tmp/"* "$JDK_DIR"; rmdir "$U/android-dev/jdk_tmp"
fi
export JAVA_HOME="$JDK_DIR"
if [ ! -f "$SDK/cmdline-tools/latest/bin/sdkmanager.bat" ]; then
  fetch "https://dl.google.com/android/repository/commandlinetools-win-11076708_latest.zip" cmdline.zip
  mkdir -p "$SDK/cmdline-tools"; rm -rf "$SDK/cmdline-tools/latest" "$SDK/cmdline-tools/cmdline-tools"
  unzip -q "$DL/cmdline.zip" -d "$SDK/cmdline-tools"; mv "$SDK/cmdline-tools/cmdline-tools" "$SDK/cmdline-tools/latest"
fi
if [ ! -x "$GRADLE_DIR/bin/gradle.bat" ]; then
  fetch "https://services.gradle.org/distributions/gradle-8.9-bin.zip" gradle.zip
  unzip -q "$DL/gradle.zip" -d "$U/android-dev"
fi
SM="$SDK/cmdline-tools/latest/bin/sdkmanager.bat"
yes | cmd //c "$(cygpath -w "$SM")" --licenses > /dev/null || true
cmd //c "$(cygpath -w "$SM")" "platform-tools" "platforms;android-34" "build-tools;34.0.0"
echo "TOOLCHAIN_OK"
