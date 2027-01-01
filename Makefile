# CordOS 顶层薄入口（仅命令转发，构建逻辑唯一归属 CMake）
SHELL := /bin/sh

BUILD_X86    ?= build/cord/x86_64
BUILD_ASAN   ?= build/cord/x86_64_asan
BUILD_TSAN   ?= build/cord/x86_64_tsan
BUILD_ARM64  ?= build/cord/arm64
PREFIX_X86   ?= $(CURDIR)/$(BUILD_X86)/install
PREFIX_ARM64 ?= $(CURDIR)/$(BUILD_ARM64)/install
JOBS         ?= $(shell nproc)
DEFCONFIG    ?= configs/x86_dev_defconfig
ARM64_CONFIG ?= configs/frdm_imx95_defconfig

.PHONY: all x86_dev_defconfig frdm_imx95_defconfig configure build test test-asan test-tsan check arm64 install install-arm64 package-x86 package-arm64 clean

all: build

x86_dev_defconfig:
	cp configs/x86_dev_defconfig .config

frdm_imx95_defconfig:
	cp configs/frdm_imx95_defconfig .config

.config:
	cp $(DEFCONFIG) .config

configure: .config
	cmake -S . -B $(BUILD_X86) -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_INSTALL_PREFIX=$(PREFIX_X86)

build: configure
	cmake --build $(BUILD_X86) -j$(JOBS)

install: build
	cmake --install $(BUILD_X86)

test: build
	ctest --test-dir $(BUILD_X86) --output-on-failure

test-asan: .config
	cmake -S . -B $(BUILD_ASAN) -G Ninja -DCMAKE_BUILD_TYPE=Debug -DCORD_ENABLE_ASAN=ON
	cmake --build $(BUILD_ASAN) -j$(JOBS)
	ctest --test-dir $(BUILD_ASAN) --output-on-failure

test-tsan: .config
	cmake -S . -B $(BUILD_TSAN) -G Ninja -DCMAKE_BUILD_TYPE=Debug -DCORD_ENABLE_TSAN=ON
	cmake --build $(BUILD_TSAN) -j$(JOBS)
	ctest --test-dir $(BUILD_TSAN) -E "sigkill|fault" --output-on-failure

check: install test
	sh scripts/check_style.sh
	sh scripts/check_link_purity.sh $(PREFIX_X86)

arm64: build
	cmake -S . -B $(BUILD_ARM64) -G Ninja \
		-DCMAKE_BUILD_TYPE=RelWithDebInfo \
		-DCMAKE_TOOLCHAIN_FILE=cmake/toolchains/aarch64-linux-gnu.cmake \
		-DCORD_CONFIG_FILE=$(CURDIR)/$(ARM64_CONFIG) \
		-DCMAKE_INSTALL_PREFIX=$(PREFIX_ARM64) \
		-DCORD_RDTC_HOST_BIN=$(abspath $(BUILD_X86))/base/rdt/cord-rdtc
	cmake --build $(BUILD_ARM64) -j$(JOBS)

install-arm64: arm64
	cmake --install $(BUILD_ARM64)
	sh scripts/check_link_purity.sh $(PREFIX_ARM64)

package-x86: install
	cpack --config $(BUILD_X86)/CPackConfig.cmake -B $(BUILD_X86)/packages

package-arm64: install-arm64
	cpack --config $(BUILD_ARM64)/CPackConfig.cmake -B $(BUILD_ARM64)/packages

clean:
	rm -rf $(BUILD_X86) $(BUILD_ASAN) $(BUILD_TSAN) $(BUILD_ARM64)
