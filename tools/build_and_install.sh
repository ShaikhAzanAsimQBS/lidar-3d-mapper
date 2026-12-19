#!/usr/bin/env bash
# Build the Android app and install it on the phone connected over USB.
set -e
export ADB_LIBUSB=0
cd "$(dirname "$0")/../android"
export JAVA_HOME="${JAVA_HOME:-$USERPROFILE/android-dev/jdk17}"
ADB="$LOCALAPPDATA/Android/Sdk/platform-tools/adb.exe"
./gradlew assembleDebug --console=plain -q
"$ADB" install -r app/build/outputs/apk/debug/app-debug.apk
"$ADB" shell am start -n com.lidarscan.app/.MainActivity
