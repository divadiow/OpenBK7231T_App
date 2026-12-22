#!/usr/bin/env bash
set -eo pipefail
platform=$1
dir=platforms/ESP-IDF
build=$dir/build-32
if [[ $platform == OpenESP32C3 ]]; then build=$dir/build-c3; fi
mkdir -p measurements
cp "$dir/sdkconfig.defaults" measurements/original
printf '| Profile | App bytes | Factory bytes |\n|---|---:|---:|\n' >> "$GITHUB_STEP_SUMMARY"
failed=0
measure() {
    local name=$1
    shift
    local out=measurements/$name
    mkdir -p "$out"
    rm -rf "$build" output/idf6test_4M
    cp measurements/original "$dir/sdkconfig.defaults"
    if [[ $name == full ]]; then sed -i '/^CONFIG_NEWLIB_NANO_FORMAT=/d' "$dir/sdkconfig.defaults"; fi
    printf '\n%s\n' "$@" >> "$dir/sdkconfig.defaults"
    if ! make APP_VERSION=idf6test_4M APP_NAME="$platform" VARIANT=4M "$platform" >"$out/build.log" 2>&1; then
        grep -E 'error:|Error|undefined reference' "$out/build.log" | tail -15 || true
        tail -12 "$out/build.log"
        failed=1
        return
    fi
    cp "$dir/sdkconfig" "$out/"
    cp "$build/OpenBeken.map" "$out/"
    local app=$(stat -c %s output/idf6test_4M/*.img)
    local factory=$(stat -c %s output/idf6test_4M/*.factory.bin)
    echo "| $name | $app | $factory |" >> "$GITHUB_STEP_SUMMARY"
    echo "MEASURE $name $app $factory"
    grep -E '^CONFIG_(LIBC_(PICOLIBC|NEWLIB|NEWLIB_NANO_FORMAT)|LOG_(DEFAULT|MAXIMUM)_LEVEL|ESP_ERR_TO_NAME_LOOKUP|COMPILER_(OPTIMIZATION_ASSERTIONS_(ENABLE|SILENT)|SAVE_RESTORE_LIBCALLS))=' "$out/sdkconfig" | sort | xargs echo "EFFECTIVE $name"
    readelf -SW "$build/OpenBeken.elf" | awk -v n="$name" '$2 ~ /^\.(flash.text|flash.rodata|iram0.text|dram0.data|dram0.bss)$/ {print "SECTION",n,$2,$6}'
    grep -E '^( \.text\.| \.rodata\.)' "$out/OpenBeken.map" | grep -E '(vfprintf|vfscanf|dtoa|esp_err_to_name|__assert_func|esp_log_write|_printf_float)' | sort -u | head -20 || true
}
lib=CONFIG_LIBC_NEWLIB=y
nano=CONFIG_LIBC_NEWLIB_NANO_FORMAT=y
silent=CONFIG_COMPILER_OPTIMIZATION_ASSERTIONS_SILENT=y
errors=CONFIG_LOG_DEFAULT_LEVEL_ERROR=y
none=CONFIG_LOG_DEFAULT_LEVEL_NONE=y
lookup=CONFIG_ESP_ERR_TO_NAME_LOOKUP=n
save=()
if [[ $platform == OpenESP32C3 ]]; then save=(CONFIG_COMPILER_SAVE_RESTORE_LIBCALLS=y); fi
if [[ $2 == release ]]; then
    measure retained "$silent" "$errors" "${save[@]}"
    measure compact "$silent" "$none" "${save[@]}"
    if (( ${#save[@]} )); then measure compact_no_lookup "$silent" "$none" "$lookup" "${save[@]}"; fi
elif [[ $2 == individual ]]; then
    measure baseline
    measure full "$lib" CONFIG_LIBC_NEWLIB_NANO_FORMAT=n
    measure nano "$lib" "$nano"
    measure silent "$silent"
    measure lookup "$lookup"
    if (( ${#save[@]} )); then measure save "${save[@]}"; fi
else
    measure log_error "$errors"
    measure log_none "$none"
    measure diagnostics "$silent" "$none" "$lookup"
    measure balanced "$lib" "$nano" "${save[@]}" "$silent" "$errors"
    measure all "$lib" "$nano" "${save[@]}" "$silent" "$none" "$lookup"
fi
exit "$failed"
