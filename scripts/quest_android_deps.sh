#!/usr/bin/env bash
# Linux x86_64. Use only if you accept the Android SDK and Meta SDK terms.
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p log/phase10
cd log/phase10
fetch() {
    local name=$1 url=$2 hash=$3 dir=$4
    if [[ ! -f "$name" ]]; then
        curl -fsSL --retry 2 "$url" -o "$name.part"
        echo "$hash  $name.part" | sha256sum -c -
        mv "$name.part" "$name"
    fi
    echo "$hash  $name" | sha256sum -c -
    if [[ ! -e "$dir/.g1-unpacked" ]]; then
        if [[ $name == *.gz ]]; then tar xzf "$name"; else unzip -oq "$name" -d "$dir"; fi
        touch "$dir/.g1-unpacked"
    fi
}
repo=https://dl.google.com/android/repository
fetch android-ndk-r27-linux.zip "$repo/android-ndk-r27-linux.zip" 2f17eb8bcbfdc40201c0b36e9a70826fcd2524ab7a2a235e2c71186c302da1dc android-ndk-r27-linux
fetch build-tools_r34-linux.zip "$repo/build-tools_r34-linux.zip" e858c4b60069d0431051b225d384413b1643e1289b00a4825aed347f25bd510f build-tools_r34-linux
fetch platform-34-ext7_r03.zip "$repo/platform-34-ext7_r03.zip" 16fdb74c55e59ae3ef52def135aec713508467bd56d7dabcd8c9be31fa8b20f3 platform-34-ext7_r03
fetch openxr_loader_for_android-1.1.53.aar https://repo.maven.apache.org/maven2/org/khronos/openxr/openxr_loader_for_android/1.1.53/openxr_loader_for_android-1.1.53.aar 8495a9cb5f792d53effbee25825557227dee2192f15455fbd2214037d0d3b97c openxr_loader_for_android-1.1.53
fetch meta.tar.gz https://codeload.github.com/meta-quest/Meta-OpenXR-SDK/tar.gz/refs/tags/v85 ecee9f5e2db94dcbd32a5d64b8fbb9d6aaf9f0a9030f317e836d3b4b7bc7f107 Meta-OpenXR-SDK-85
