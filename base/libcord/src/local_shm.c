/**
 * @file local_shm.c
 * @brief 公开版本/错误/时钟符号、INV-17 名称与选项校验、本地 SHM 文件访问实现。
 *
 * 唯一职责：cord_abi_version / cord_err_str / cord_now_mono_ns 三个公开基础符号，
 * 以及名称与 options 校验、随机实例 ID、TMPFS_MAGIC 核验、原子临时文件发布、
 * 已有 SHM 打开与通用头部校验。零堆分配、零可变全局单例。
 */

#include "internal.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/magic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/random.h>
#include <sys/stat.h>
#include <sys/statfs.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

#define CORD_INV17_NAME_MAX 47u
#define CORD_INST_IDENT_MAX 20u
#define CORD_EP_IDENT_MAX 16u
#define CORD_OPTS_MAX_BYTES 4096u
#define CORD_KNOWN_INCOMPAT_MASK \
    (CORD_INCOMPAT_F_RT_NO_SYSCALL | CORD_INCOMPAT_F_IC_SHM | CORD_INCOMPAT_F_HAS_FUTEX)

/* ------------------------------------------------------------------------- */
/* 公开版本 / 错误字符串 / 单调时钟                                          */
/* ------------------------------------------------------------------------- */

CORD_ABI_EXPORT uint32_t cord_abi_version(void) { return CORD_ABI_VERSION; }

CORD_ABI_EXPORT const char* cord_err_str(int32_t err) {
    switch (err) {
    case CORD_OK:
        return "CORD_OK";
    case CORD_ERR_INVAL:
        return "CORD_ERR_INVAL";
    case CORD_ERR_NOMEM:
        return "CORD_ERR_NOMEM";
    case CORD_ERR_NOENT:
        return "CORD_ERR_NOENT";
    case CORD_ERR_PERM:
        return "CORD_ERR_PERM";
    case CORD_ERR_IO:
        return "CORD_ERR_IO";
    case CORD_ERR_UNSUPPORTED:
        return "CORD_ERR_UNSUPPORTED";
    case CORD_ERR_RANGE:
        return "CORD_ERR_RANGE";
    case CORD_ERR_BUSY:
        return "CORD_ERR_BUSY";
    case CORD_ERR_AGAIN:
        return "CORD_ERR_AGAIN";
    case CORD_ERR_TIMEOUT:
        return "CORD_ERR_TIMEOUT";
    case CORD_ERR_SESSION_CHANGED:
        return "CORD_ERR_SESSION_CHANGED";
    case CORD_ERR_POOL_EXHAUSTED:
        return "CORD_ERR_POOL_EXHAUSTED";
    case CORD_ERR_LEASE_EVICTED:
        return "CORD_ERR_LEASE_EVICTED";
    case CORD_ERR_PEER_DEAD:
        return "CORD_ERR_PEER_DEAD";
    case CORD_ERR_ACTIVE_LEASES:
        return "CORD_ERR_ACTIVE_LEASES";
    case CORD_ERR_ABI_MISMATCH:
        return "CORD_ERR_ABI_MISMATCH";
    case CORD_ERR_INCOMPAT_FLAGS:
        return "CORD_ERR_INCOMPAT_FLAGS";
    case CORD_ERR_LAYOUT_MISMATCH:
        return "CORD_ERR_LAYOUT_MISMATCH";
    case CORD_ERR_SCHEMA_MISMATCH:
        return "CORD_ERR_SCHEMA_MISMATCH";
    case CORD_ERR_CORRUPT:
        return "CORD_ERR_CORRUPT";
    default:
        return "CORD_ERR_UNKNOWN";
    }
}

CORD_ABI_EXPORT uint64_t cord_now_mono_ns(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        return 0u;
    }
    return ((uint64_t)ts.tv_sec * 1000000000ull) + (uint64_t)ts.tv_nsec;
}

/* ------------------------------------------------------------------------- */
/* 名称与选项校验                                                            */
/* ------------------------------------------------------------------------- */

static int name_char_ok(char c) { return (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || (c == '_'); }

static int seg_eq(const char* seg, size_t len, const char* lit) {
    size_t lit_len = strlen(lit);
    if (lit_len != len) {
        return 0;
    }
    return memcmp(seg, lit, len) == 0;
}

static int validate_ident(const char* seg, size_t len, size_t max_len) {
    size_t i;
    if (len == 0u || len > max_len) {
        return 0;
    }
    if (!(seg[0] >= 'a' && seg[0] <= 'z')) {
        return 0;
    }
    for (i = 1u; i < len; ++i) {
        if (!name_char_ok(seg[i])) {
            return 0;
        }
    }
    return 1;
}

int32_t name_validate(const char* name) {
    size_t len;
    const char* cat;
    const char* inst;
    const char* ep;
    const char* slash1;
    const char* slash2;
    size_t cat_len;
    size_t inst_len;
    size_t ep_len;
    int cat_ok;

    if (name == NULL) {
        return CORD_ERR_INVAL;
    }
    len = strlen(name);
    if (len == 0u || len > CORD_INV17_NAME_MAX) {
        return CORD_ERR_INVAL;
    }
    if (len < 6u || memcmp(name, "cord/", 5u) != 0) {
        return CORD_ERR_INVAL;
    }
    cat = name + 5;
    slash1 = strchr(cat, '/');
    if (slash1 == NULL) {
        return CORD_ERR_INVAL;
    }
    slash2 = strchr(slash1 + 1, '/');
    if (slash2 == NULL) {
        return CORD_ERR_INVAL;
    }
    if (strchr(slash2 + 1, '/') != NULL) {
        return CORD_ERR_INVAL;
    }
    inst = slash1 + 1;
    ep = slash2 + 1;
    cat_len = (size_t)(slash1 - cat);
    inst_len = (size_t)(slash2 - inst);
    ep_len = (size_t)((name + len) - ep);

    cat_ok = seg_eq(cat, cat_len, "sys") || seg_eq(cat, cat_len, "actuator") ||
             seg_eq(cat, cat_len, "sensor") || seg_eq(cat, cat_len, "periph") ||
             seg_eq(cat, cat_len, "motion") || seg_eq(cat, cat_len, "app");
    if (!cat_ok) {
        return CORD_ERR_INVAL;
    }
    if (!validate_ident(inst, inst_len, CORD_INST_IDENT_MAX)) {
        return CORD_ERR_INVAL;
    }
    if (!validate_ident(ep, ep_len, CORD_EP_IDENT_MAX)) {
        return CORD_ERR_INVAL;
    }
    return CORD_OK;
}

int32_t opts_validate(const void* opts, uint32_t min_size, uint32_t known_size, uint32_t flags,
                      uint32_t allowed_flags) {
    const uint8_t* raw;
    uint32_t struct_size = 0u;
    uint32_t i;

    if (opts == NULL) {
        return CORD_ERR_INVAL;
    }
    raw = (const uint8_t*)opts;
    memcpy(&struct_size, raw, sizeof(struct_size));
    if (struct_size < min_size) {
        return CORD_ERR_INVAL;
    }
    if (struct_size > CORD_OPTS_MAX_BYTES) {
        return CORD_ERR_INVAL;
    }
    if ((flags & ~allowed_flags) != 0u) {
        return CORD_ERR_INVAL;
    }
    if (struct_size > known_size) {
        for (i = known_size; i < struct_size; ++i) {
            if (raw[i] != 0u) {
                return CORD_ERR_UNSUPPORTED;
            }
        }
    }
    return CORD_OK;
}

uint32_t rand_u32_nonzero(void) {
    uint32_t val = 0u;
    ssize_t got;
    got = getrandom(&val, sizeof(val), 0u);
    if (got != (ssize_t)sizeof(val)) {
        uint64_t mix = cord_now_mono_ns() ^ ((uint64_t)getpid() << 16);
        val = (uint32_t)(mix & 0xFFFFFFFFull);
    }
    if (val == 0u) {
        val = 1u;
    }
    return val;
}

/* ------------------------------------------------------------------------- */
/* 本地 SHM 文件访问                                                          */
/* ------------------------------------------------------------------------- */

int32_t shm_verify_fs(int fd) {
    struct statfs st;
    const char* allow;
    if (fd < 0) {
        return CORD_ERR_INVAL;
    }
    if (fstatfs(fd, &st) != 0) {
        return CORD_ERR_IO;
    }
    if (st.f_type != TMPFS_MAGIC) {
        allow = getenv("CORD_ALLOW_NON_TMPFS");
        if (allow == NULL || allow[0] != '1' || allow[1] != '\0') {
            return CORD_ERR_IO;
        }
    }
    return CORD_OK;
}

int32_t shm_create_atomic(const char* shm_path, uint32_t total_bytes, int* out_fd, void** out_map,
                          char* out_tmp_path, size_t tmp_cap) {
    int fd = -1;
    void* map = MAP_FAILED;
    int32_t rc;
    uint32_t attempt;
    int created = 0;

    if (shm_path == NULL || out_fd == NULL || out_map == NULL || out_tmp_path == NULL || tmp_cap == 0u ||
        total_bytes == 0u) {
        return CORD_ERR_INVAL;
    }
    out_tmp_path[0] = '\0';

    for (attempt = 0u; attempt < 4u; ++attempt) {
        uint32_t rnd = rand_u32_nonzero();
        int n = snprintf(out_tmp_path, tmp_cap, "%s.tmp.%ld.%u", shm_path, (long)getpid(), (unsigned int)rnd);
        if (n < 0 || (size_t)n >= tmp_cap) {
            return CORD_ERR_RANGE;
        }
        fd = open(out_tmp_path, O_RDWR | O_CREAT | O_EXCL | O_CLOEXEC, S_IRUSR | S_IWUSR | S_IRGRP | S_IWGRP);
        if (fd >= 0) {
            created = 1;
            break;
        }
        if (errno != EEXIST) {
            return errno_to_rc(errno);
        }
        out_tmp_path[0] = '\0';
    }
    if (created == 0 || fd < 0) {
        return CORD_ERR_BUSY;
    }
    if (fchmod(fd, (mode_t)0660) != 0 && errno != EPERM) {
        rc = CORD_ERR_IO;
        goto err_created;
    }

    rc = shm_verify_fs(fd);
    if (rc != CORD_OK) {
        goto err_created;
    }
    if (ftruncate(fd, (off_t)total_bytes) != 0) {
        rc = CORD_ERR_IO;
        goto err_created;
    }
    map = mmap(NULL, (size_t)total_bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (map == MAP_FAILED) {
        map = MAP_FAILED;
        rc = CORD_ERR_NOMEM;
        goto err_created;
    }
    *out_fd = fd;
    *out_map = map;
    return CORD_OK;

err_created:
    if (out_tmp_path[0] != '\0') {
        (void)unlink(out_tmp_path);
        out_tmp_path[0] = '\0';
    }
    if (map != MAP_FAILED) {
        (void)munmap(map, (size_t)total_bytes);
    }
    if (fd >= 0) {
        (void)close(fd);
    }
    return rc;
}

int32_t shm_publish_rename(const char* tmp_path, const char* final_path) {
    if (tmp_path == NULL || final_path == NULL) {
        return CORD_ERR_INVAL;
    }
    if (rename(tmp_path, final_path) != 0) {
        return CORD_ERR_IO;
    }
    return CORD_OK;
}

int32_t shm_open_existing(const char* shm_path, int write_mode, uint32_t min_bytes, int* out_fd,
                          void** out_map, uint32_t* out_file_bytes) {
    int fd = -1;
    void* map = MAP_FAILED;
    struct stat st;
    int32_t rc = CORD_ERR_IO;
    int flags;
    int prot;
    size_t map_len;

    if (shm_path == NULL || out_fd == NULL || out_map == NULL || out_file_bytes == NULL || min_bytes == 0u) {
        return CORD_ERR_INVAL;
    }
    flags = (write_mode != 0) ? (O_RDWR | O_CLOEXEC) : (O_RDONLY | O_CLOEXEC);
    fd = open(shm_path, flags);
    if (fd < 0) {
        return errno_to_rc(errno);
    }
    if (fstat(fd, &st) != 0) {
        rc = CORD_ERR_IO;
        goto err_fd;
    }
    if (st.st_size <= 0) {
        rc = CORD_ERR_CORRUPT;
        goto err_fd;
    }
    if ((uint64_t)st.st_size > 0xFFFFFFFFull) {
        rc = CORD_ERR_CORRUPT;
        goto err_fd;
    }
    if ((uint64_t)st.st_size < (uint64_t)min_bytes) {
        rc = CORD_ERR_CORRUPT;
        goto err_fd;
    }
    map_len = (size_t)st.st_size;
    prot = (write_mode != 0) ? (PROT_READ | PROT_WRITE) : PROT_READ;
    map = mmap(NULL, map_len, prot, MAP_SHARED, fd, 0);
    if (map == MAP_FAILED) {
        rc = CORD_ERR_NOMEM;
        goto err_fd;
    }
    *out_fd = fd;
    *out_map = map;
    *out_file_bytes = (uint32_t)st.st_size;
    return CORD_OK;

err_fd:
    if (fd >= 0) {
        (void)close(fd);
    }
    return rc;
}

int32_t shm_validate_hdr(const cord_shm_hdr_t* hdr, uint32_t expected_kind, uint32_t file_bytes,
                         uint64_t expected_schema_hash, uint64_t expected_layout_hash) {
    if (hdr == NULL) {
        return CORD_ERR_INVAL;
    }
    if (hdr->magic != CORD_SHM_MAGIC) {
        return CORD_ERR_CORRUPT;
    }
    if (hdr->hdr_size != CORD_SHM_HDR_BYTES) {
        return CORD_ERR_CORRUPT;
    }
    if ((hdr->abi_version >> 16) != CORD_ABI_MAJOR) {
        return CORD_ERR_ABI_MISMATCH;
    }
    if (hdr->kind != expected_kind) {
        return CORD_ERR_INVAL;
    }
    if ((hdr->incompat_flags & ~CORD_KNOWN_INCOMPAT_MASK) != 0u) {
        return CORD_ERR_INCOMPAT_FLAGS;
    }
    if (hdr->total_size_bytes < CORD_SHM_HDR_BYTES || hdr->total_size_bytes > file_bytes) {
        return CORD_ERR_CORRUPT;
    }
    if (expected_schema_hash != 0u && hdr->schema_hash != expected_schema_hash) {
        return CORD_ERR_SCHEMA_MISMATCH;
    }
    if (expected_layout_hash != 0u && hdr->layout_hash != expected_layout_hash) {
        return CORD_ERR_LAYOUT_MISMATCH;
    }
    return CORD_OK;
}
