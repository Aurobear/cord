#!/bin/sh
# CordOS 链接纯净、DT_RUNPATH、符号白名单与 ARM64 无 RMW 检查（纯 POSIX sh，零 Python，fail-closed）
set -eu

if [ "$#" -lt 1 ]; then
    printf 'Usage: %s <install-prefix> [libcord.map]\n' "$0" >&2
    exit 2
fi

PREFIX="$1"
ROOT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
MAP_FILE="${2:-$ROOT_DIR/base/libcord/src/libcord.map}"
FAIL=0

TMP_EXP=""
TMP_ALL=""
cleanup() {
    rm -f "$TMP_EXP" "$TMP_ALL"
}
trap cleanup EXIT INT TERM

fail() {
    printf '[PURITY FAIL] %s\n' "$1" >&2
    FAIL=1
}

if [ ! -d "$PREFIX" ]; then
    fail "安装目录不存在: $PREFIX"
    exit 1
fi

for tool in readelf nm; do
    if ! command -v "$tool" >/dev/null 2>&1; then
        fail "缺少必需二进制检查工具: $tool"
        exit 1
    fi
done

if [ ! -f "$MAP_FILE" ]; then
    fail "缺少符号白名单文件: $MAP_FILE"
    exit 1
fi

check_rpath() {
    bin="$1"
    expected="$2"
    dyn=$(readelf -d "$bin" 2>/dev/null || true)
    if printf '%s\n' "$dyn" | grep -q '(RPATH)'; then
        fail "$bin 含禁止的 DT_RPATH"
    fi
    if printf '%s\n' "$dyn" | grep -qE '/home/|/workspace/|/build/|/tmp/'; then
        fail "$bin 含构建机绝对路径残留"
    fi
    runpath=$(printf '%s\n' "$dyn" | sed -n 's/.*(RUNPATH).*Library runpath: \[\(.*\)\]/\1/p')
    if [ "$runpath" != "$expected" ]; then
        fail "$bin DT_RUNPATH 不匹配: got=[$runpath] expected=[$expected]"
    fi
}

check_forbidden_needed() {
    bin="$1"
    forbid_re="$2"
    needed=$(readelf -d "$bin" 2>/dev/null | sed -n 's/.*(NEEDED).*Shared library: \[\(.*\)\]/\1/p')
    bad=$(printf '%s\n' "$needed" | grep -E "$forbid_re" || true)
    if [ -n "$bad" ]; then
        fail "$bin 包含禁止的 DT_NEEDED: $bad"
    fi
}

# 1. 检查 bin/*（至少检查到 1 个可执行产物，fail-closed）
BIN_COUNT=0
if [ -d "$PREFIX/bin" ]; then
    for f in "$PREFIX/bin"/*; do
        [ -f "$f" ] && [ ! -L "$f" ] || continue
        BIN_COUNT=$((BIN_COUNT + 1))
        check_rpath "$f" '$ORIGIN:$ORIGIN/../lib:$ORIGIN/../lib/cord'
        base=$(basename "$f")
        case "$base" in
            cord-rdtc)
                check_forbidden_needed "$f" 'libzenohc|libethercat|libfastdds|librclcpp|libmujoco|libpython|libcrypto'
                ;;
            cord-hald|cord-periphd|cordctl|cord-record)
                check_forbidden_needed "$f" 'libzenohc|libethercat|libfastdds|librclcpp|libmujoco|libpython'
                ;;
            cord-linkd)
                check_forbidden_needed "$f" 'libethercat|libfastdds|librclcpp|libmujoco|libpython'
                ;;
            cord-simd)
                check_forbidden_needed "$f" 'libzenohc|libethercat|libfastdds|librclcpp|libmujoco|libpython'
                ;;
            cord-ros2d)
                check_forbidden_needed "$f" 'libzenohc|libethercat|libmujoco|libpython'
                ;;
            *)
                check_forbidden_needed "$f" 'libzenohc|libethercat|libfastdds|librclcpp|libmujoco|libpython'
                ;;
        esac
    done
fi
if [ "$BIN_COUNT" -eq 0 ]; then
    fail "$PREFIX/bin 下未发现任何已安装可执行文件"
fi

# 2. 检查 libcord.so.*（兼容 lib/、lib64/、多架构 lib/<triple>/，且至少命中 1 个）
LIBCORD_COUNT=0
for dir in "$PREFIX/lib" "$PREFIX/lib64" "$PREFIX/lib"/*; do
    [ -d "$dir" ] || continue
    for f in "$dir"/libcord.so.*; do
        [ -f "$f" ] && [ ! -L "$f" ] || continue
        LIBCORD_COUNT=$((LIBCORD_COUNT + 1))
        check_rpath "$f" '$ORIGIN:$ORIGIN/cord'
        check_forbidden_needed "$f" 'libstdc\+\+|libzenohc|libethercat|libfastdds|librclcpp|libmujoco|libpython'

        # 全部已定义动态符号核验（含 T/W/D/R/B/V，排除版本标签 A 与未定义 U）
        TMP_EXP=$(mktemp /tmp/cord_exp.XXXXXX)
        TMP_ALL=$(mktemp /tmp/cord_all.XXXXXX)
        nm -D --defined-only "$f" \
            | awk '$2 !~ /^[UwvA]$/ {sub(/@@.*/, "", $3); print $3}' \
            | sort -u > "$TMP_EXP"
        sed -n 's/^[[:space:]]*\(cord_[a-z0-9_]*\);.*/\1/p' "$MAP_FILE" \
            | sort -u > "$TMP_ALL"
        extra=$(comm -23 "$TMP_EXP" "$TMP_ALL" || true)
        missing=$(comm -13 "$TMP_EXP" "$TMP_ALL" || true)
        rm -f "$TMP_EXP" "$TMP_ALL"
        TMP_EXP=""
        TMP_ALL=""
        if [ -n "$extra" ]; then
            fail "$f 存在未登记在 libcord.map 的导出符号: $extra"
        fi
        if [ -n "$missing" ]; then
            fail "$f 缺少 libcord.map 声明的符号: $missing"
        fi

        # ARM64 无 RMW 审计（AArch64 ELF 必须具备 objdump，缺工具 fail-closed）
        if readelf -h "$f" 2>/dev/null | grep -q 'AArch64'; then
            OBJDUMP=""
            if command -v aarch64-linux-gnu-objdump >/dev/null 2>&1; then
                OBJDUMP="aarch64-linux-gnu-objdump"
            elif [ "$(uname -m)" = "aarch64" ] && command -v objdump >/dev/null 2>&1; then
                OBJDUMP="objdump"
            else
                fail "$f 为 AArch64 产物但缺少 aarch64-linux-gnu-objdump，拒绝跳过 RMW 审计"
            fi
            if [ -n "$OBJDUMP" ]; then
                # 覆盖 LL/SC（含 b/h/p 变体）与全部 LSE（含 a/l/al 组合与 b/h 变体，及 st* 无返回族）
                RMW_RE='\b(ld[a]?x[rp][bh]?|stl?x[rp][bh]?|casp?(a|l|al)?[bh]?|swp(a|l|al)?[bh]?|(ld|st)(add|clr|eor|set|smax|smin|umax|umin)(a|l|al)?[bh]?)\b'
                rmw=$("$OBJDUMP" -d "$f" | grep -E "$RMW_RE" || true)
                if [ -n "$rmw" ]; then
                    fail "$f (AArch64) 含禁止的 LL/SC 或 LSE RMW 原子指令"
                fi
            fi
            outl=$(nm -u "$f" | grep '__aarch64_' || true)
            if [ -n "$outl" ]; then
                fail "$f (AArch64) 含禁止的 __aarch64_* outline atomics 符号: $outl"
            fi
        fi
    done
done

if [ "$LIBCORD_COUNT" -eq 0 ]; then
    fail "$PREFIX 下未发现任何已安装的 libcord.so.*"
fi

if [ "$FAIL" -ne 0 ]; then
    exit 1
fi
printf '[PURITY OK] check_link_purity.sh passed for %s (bins=%d, libcord=%d)\n' "$PREFIX" "$BIN_COUNT" "$LIBCORD_COUNT"
