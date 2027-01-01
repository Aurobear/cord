#!/bin/sh
# CordOS 轻量规范巡检脚本（纯 POSIX sh，零 Python）
set -eu

ROOT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
FAIL=0

fail() {
    printf '[STYLE FAIL] %b\n' "$1" >&2
    FAIL=1
}

# 1. 全栈零 Python 红线（禁止 .py 文件、python shebang 及构建脚本调用 python）
PY_FILES=$(find "$ROOT_DIR/base" "$ROOT_DIR/hal" "$ROOT_DIR/services" "$ROOT_DIR/bridges" \
    "$ROOT_DIR/ports" "$ROOT_DIR/tools" "$ROOT_DIR/cmake" "$ROOT_DIR/scripts" \
    -name '*.py' 2>/dev/null || true)
if [ -n "$PY_FILES" ]; then
    fail "工程源码树禁止存在 .py 文件: $PY_FILES"
fi
PY_SHEBANG=$(grep -rnE '^#!.*python' "$ROOT_DIR/scripts" "$ROOT_DIR/cmake" "$ROOT_DIR/Makefile" 2>/dev/null || true)
if [ -n "$PY_SHEBANG" ]; then
    fail "构建与脚本目录禁止存在 Python shebang:\n$PY_SHEBANG"
fi
PY_CALL=$(grep -rnE '\bpython3?\b' "$ROOT_DIR/CMakeLists.txt" "$ROOT_DIR/Makefile" "$ROOT_DIR/cmake" \
    "$ROOT_DIR/base/libcord/CMakeLists.txt" "$ROOT_DIR/base/rdt/CMakeLists.txt" \
    "$ROOT_DIR/hal/CMakeLists.txt" "$ROOT_DIR/ports/rtos/CMakeLists.txt" \
    "$ROOT_DIR/tools/CMakeLists.txt" 2>/dev/null \
    | grep -vE '^[^:]+:[0-9]+:[[:space:]]*#|零 Python|零Python' || true)
if [ -n "$PY_CALL" ]; then
    fail "构建文件禁止调用 python/python3:\n$PY_CALL"
fi

# 2. hal/core/ 与 hal/drivers/ 与 hal/include/ 纯核心禁 POSIX/Linux 头文件，且 hal/ 禁反向包含 hald/backend.h
if [ -d "$ROOT_DIR/hal" ]; then
    POSIX_HITS=$(grep -rnE '#include[[:space:]]*<((pthread|dlfcn|unistd|fcntl|signal)\.h|(sys|linux)/[^>]+)>' \
        "$ROOT_DIR/hal/core" "$ROOT_DIR/hal/drivers" "$ROOT_DIR/hal/include" 2>/dev/null || true)
    if [ -n "$POSIX_HITS" ]; then
        fail "hal/ 纯核心存在禁用 POSIX/Linux 头文件:\n$POSIX_HITS"
    fi
    HAL_BACKEND_HITS=$(grep -rnE 'cord/hald/backend\.h' "$ROOT_DIR/hal" 2>/dev/null || true)
    if [ -n "$HAL_BACKEND_HITS" ]; then
        fail "hal/ 禁止反向依赖 services/hald/include/cord/hald/backend.h:\n$HAL_BACKEND_HITS"
    fi
fi

# 3. base/libcord/src/ 禁堆分配 malloc/calloc/realloc/free
if [ -d "$ROOT_DIR/base/libcord/src" ]; then
    ALLOC_HITS=$(grep -rnE '\b(malloc|calloc|realloc|free)\s*\(' "$ROOT_DIR/base/libcord/src" 2>/dev/null || true)
    if [ -n "$ALLOC_HITS" ]; then
        fail "base/libcord/src/ 严禁堆分配:\n$ALLOC_HITS"
    fi
fi

# 4. 禁 ../ 相对上跳 #include
REL_HITS=$(grep -rnE '#include\s*"\.\./' "$ROOT_DIR/base" "$ROOT_DIR/hal" "$ROOT_DIR/services" \
    "$ROOT_DIR/bridges" "$ROOT_DIR/tools" 2>/dev/null || true)
if [ -n "$REL_HITS" ]; then
    fail "禁止使用 ../ 相对上跳 #include:\n$REL_HITS"
fi

# 5. 单测目录禁裸 assert(
TEST_ASSERTS=$(grep -rnE '\bassert\s*\(' \
    "$ROOT_DIR/base/libcord/tests" "$ROOT_DIR/base/rdt/tests" \
    "$ROOT_DIR/hal/tests" "$ROOT_DIR/hal/bus/tests" \
    "$ROOT_DIR/services/hald/tests" "$ROOT_DIR/services/periphd/tests" "$ROOT_DIR/services/linkd/tests" \
    "$ROOT_DIR/bridges/simd/tests" "$ROOT_DIR/bridges/ros2d/tests" \
    "$ROOT_DIR/tools/tests" "$ROOT_DIR/tools/benchmarks" 2>/dev/null || true)
if [ -n "$TEST_ASSERTS" ]; then
    fail "单测目录禁止使用会被 NDEBUG 清空的裸 assert():\n$TEST_ASSERTS"
fi

# 6. 开源卫生：禁止在源码与文档中硬编码私有内网 IP、本机用户路径或私有出厂分区路径
SCAN_TARGETS="$ROOT_DIR/base $ROOT_DIR/hal $ROOT_DIR/services $ROOT_DIR/bridges $ROOT_DIR/ports $ROOT_DIR/tools $ROOT_DIR/cmake $ROOT_DIR/configs $ROOT_DIR/scripts"
if [ -d "$ROOT_DIR/docs" ]; then
    SCAN_TARGETS="$SCAN_TARGETS $ROOT_DIR/docs"
fi
if [ -f "$ROOT_DIR/README.md" ]; then
    SCAN_TARGETS="$SCAN_TARGETS $ROOT_DIR/README.md"
fi
LEAK_HITS=$(grep -rnE \
    --exclude='check_style.sh' \
    --exclude='check_link_purity.sh' \
    '(\b192\.168\.[0-9]+\.[0-9]+\b|/home/[a-zA-Z0-9._-]+/|/factory/)' \
    $SCAN_TARGETS 2>/dev/null || true)
if [ -n "$LEAK_HITS" ]; then
    fail "发现疑似私有内网 IP 或本机/出厂路径（请使用 RFC 5737 示例网段与中性路径）:\n$LEAK_HITS"
fi

# 可选：通过环境变量 CORD_BANNED_TERMS_FILE 注入私有敏感词正则文件做发布前自检
if [ -n "${CORD_BANNED_TERMS_FILE:-}" ] && [ -f "$CORD_BANNED_TERMS_FILE" ]; then
    TERM_HITS=$(grep -rniEf "$CORD_BANNED_TERMS_FILE" \
        --exclude='check_style.sh' \
        $SCAN_TARGETS 2>/dev/null || true)
    if [ -n "$TERM_HITS" ]; then
        fail "命中私有敏感词表 ($CORD_BANNED_TERMS_FILE):\n$TERM_HITS"
    fi
fi

if [ "$FAIL" -ne 0 ]; then
    exit 1
fi
printf '[STYLE OK] check_style.sh passed (zero Python, zero alloc in libcord, zero bad includes/asserts, open-source hygiene ok)\n'
