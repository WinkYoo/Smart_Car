#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"

# 默认路径来自芯片资料中 Main/CMakeLists.txt。可通过 CC 指定实际编译器。
compiler="${CC:-/opt/loongson-gnu-toolchain-8.3-x86_64-loongarch64-linux-gnu-rc1.3-1/bin/loongarch64-linux-gnu-gcc}"
if ! command -v "$compiler" >/dev/null 2>&1; then
    printf '找不到交叉编译器：%s\n' "$compiler" >&2
    printf '请先安装板厂配套工具链，或设置 CC=/实际路径/bin/loongarch64-linux-gnu-gcc\n' >&2
    exit 1
fi
"$compiler" -std=c11 -O2 -Wall -Wextra -Werror led_blink.c -o led_blink
printf '编译完成：%s/led_blink\n' "$PWD"
if command -v file >/dev/null 2>&1; then
    file led_blink
fi
