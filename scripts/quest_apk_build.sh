#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
app=$PWD/android/g1_quest_reader/app
d=$PWD/log/phase10
ndk=$d/android-ndk-r27-linux/android-ndk-r27
bt=$d/build-tools_r34-linux/android-14
jar=$d/platform-34-ext7_r03/android-34/android.jar
b=$d/out
src=${READER_SOURCE:-$app/src/main.cpp}
cmake -S "$app" -B "$b" -DDEPS="$d" -DREADER_SOURCE="$src" \
  -DCMAKE_TOOLCHAIN_FILE="$ndk/build/cmake/android.toolchain.cmake" \
  -DANDROID_ABI=arm64-v8a -DANDROID_PLATFORM=android-29 -DANDROID_STL=c++_shared \
  -DCMAKE_BUILD_TYPE=Release
cmake --build "$b" --parallel 6
[[ "$src" == "$app/src/main.cpp" ]] || exit 0
cd "$b"
lib=lib/arm64-v8a
llvm=$ndk/toolchains/llvm/prebuilt/linux-x86_64
mkdir -p "$lib" classes
cp libg1reader.so "$llvm/sysroot/usr/lib/aarch64-linux-android/libc++_shared.so" \
  "$d/Meta-OpenXR-SDK-85/Samples/3rdParty/khronos/ktx/lib/android/arm64-v8a/libktx.so" \
  "$d/openxr_loader_for_android-1.1.53/jni/arm64-v8a/libopenxr_loader.so" "$lib/"
"$llvm/bin/llvm-strip" --strip-unneeded "$lib"/*.so
javac -source 8 -target 8 -bootclasspath "$jar" -d classes "$app/MainActivity.java"
"$bt/d8" --min-api 29 --lib "$jar" --output . classes/com/asanolab/g1/questreader/MainActivity.class
"$bt/aapt" package -f -M "$app/AndroidManifest.xml" -I "$jar" -F base.apk
zip -q base.apk classes.dex "$lib"/*.so
"$bt/zipalign" -f 4 base.apk aligned.apk
umask 077
key="$d/local-debug.jks"
if [[ ! -f "$key" ]]; then
    keytool -genkeypair -keystore "$key" -alias androiddebugkey -storepass android \
      -keypass android -keyalg RSA -keysize 2048 -validity 10000 -dname 'CN=G1 Local Debug'
fi
apk=$d/G1QuestReader.apk
"$bt/apksigner" sign --ks "$key" --ks-pass pass:android --out "$apk" aligned.apk
"$bt/apksigner" verify --verbose "$apk"
"$bt/aapt" dump badging "$apk" | grep -E '^(package:|launchable-activity:|native-code:|uses-feature:.*PASSTHROUGH)'
sha256sum "$apk"
