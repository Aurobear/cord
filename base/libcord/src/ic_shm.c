/**
 * @file ic_shm.c
 * @brief ic_shm 跨核共享区目录解析与多域安全页/通道条目映射。
 *
 * 唯一职责：按冻结契约解析 +0x1000 的 cord_ic_dir_t，提供安全页（+0x2000）
 * 与具名通道条目的映射；严格零 RMW 指令、前 4096B 只读隔离，绝不改写
 * cord_ic_dir_t 与前 64B ic_region_hdr。
 */

#include "internal.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifndef CONFIG_CORD_IC_SHM
#define CONFIG_CORD_IC_SHM 0
#endif

#if CONFIG_CORD_IC_SHM == 0

int32_t ic_shm_open_entry(const char* name, uint32_t expected_kind, int write_mode, uint64_t ic_base_addr,
                          uint32_t ic_region_bytes, uint64_t expected_ic_layout_hash, ic_mapping_t* out_map) {
    (void)name;
    (void)expected_kind;
    (void)write_mode;
    (void)ic_base_addr;
    (void)ic_region_bytes;
    (void)expected_ic_layout_hash;
    (void)out_map;
    return CORD_ERR_UNSUPPORTED;
}

int32_t ic_shm_open_safety(int write_mode, uint64_t ic_base_addr, uint32_t ic_region_bytes,
                           uint64_t expected_ic_layout_hash, ic_mapping_t* out_map) {
    (void)write_mode;
    (void)ic_base_addr;
    (void)ic_region_bytes;
    (void)expected_ic_layout_hash;
    (void)out_map;
    return CORD_ERR_UNSUPPORTED;
}

void ic_shm_close(ic_mapping_t* m) { (void)m; }

#else /* CONFIG_CORD_IC_SHM == 1 */

#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#define CORD_IC_DIR_OFFSET 0x1000u
#define CORD_IC_DATA_MIN_OFFSET 0x2000u
#define CORD_IC_MIN_REGION_BYTES 0x2000u
#define CORD_IC_DEFAULT_DEV "/dev/cord_ic_shm0"

/* 目录头字段偏移（cord_ic_dir_t 冻结布局） */
#define CORD_IC_DIR_OFF_MAGIC 0x00u
#define CORD_IC_DIR_OFF_ABI 0x04u
#define CORD_IC_DIR_OFF_COUNT 0x08u
#define CORD_IC_DIR_OFF_REGION 0x0Cu
#define CORD_IC_DIR_OFF_HASH 0x10u
#define CORD_IC_DIR_OFF_SAFETY_OFF 0x18u
#define CORD_IC_DIR_OFF_SAFETY_LEN 0x1Cu
#define CORD_IC_DIR_OFF_ENTRIES 0x40u

/* 目录条目字段偏移（cord_ic_dir_entry_t 冻结布局） */
#define CORD_IC_ENT_OFF_KIND 0x00u
#define CORD_IC_ENT_OFF_OFFSET 0x04u
#define CORD_IC_ENT_OFF_SIZE 0x08u
#define CORD_IC_ENT_OFF_NAME 0x18u
#define CORD_IC_ENT_BYTES 128u

/* 以 32/64 位对齐加载读取共享区（绝不产生 RMW 原子指令） */
static uint32_t load_u32_at(const void* base, size_t off) {
    return cord_load_u32((const uint32_t*)(const void*)((const uint8_t*)base + off));
}

static uint64_t load_u64_at(const void* base, size_t off) {
    return cord_load_u64((const uint64_t*)(const void*)((const uint8_t*)base + off));
}

/* 逐 32 位字打包读取 48B 名称字段，避免对跨核区做非对齐访问 */
static void read_name(char* dst, const void* base, size_t off) {
    uint32_t w;
    for (w = 0u; w < (uint32_t)(CORD_NAME_MAX_BYTES / 4u); ++w) {
        uint32_t word = load_u32_at(base, off + (size_t)w * 4u);
        dst[w * 4u] = (char)(word & 0xFFu);
        dst[w * 4u + 1u] = (char)((word >> 8) & 0xFFu);
        dst[w * 4u + 2u] = (char)((word >> 16) & 0xFFu);
        dst[w * 4u + 3u] = (char)((word >> 24) & 0xFFu);
    }
    dst[CORD_NAME_MAX_BYTES - 1u] = '\0';
}

/* 打开跨核共享区：优先注入基址（裸机/RTOS/单测），否则 mmap 设备节点 */
static int32_t map_region(int write_mode, uint64_t ic_base_addr, uint32_t ic_region_bytes,
                          ic_mapping_t* out_map) {
    int32_t rc = CORD_OK;
    int fd = -1;
    void* base = NULL;
    uint32_t bytes = 0u;
    int prot;

    out_map->fd = -1;
    out_map->region_base = NULL;
    out_map->region_bytes = 0u;
    out_map->entry_ptr = NULL;
    out_map->entry_bytes = 0u;
    out_map->ic_layout_hash = 0ULL;

    if (ic_base_addr != 0ULL) {
        if (ic_region_bytes < CORD_IC_MIN_REGION_BYTES) {
            return CORD_ERR_INVAL;
        }
        /* 注入式映射：不调用 open/mmap，也不在 close 时 munmap */
        out_map->region_base = (void*)(uintptr_t)ic_base_addr;
        out_map->region_bytes = ic_region_bytes;
        out_map->fd = -1;
        return CORD_OK;
    }

    {
        const char* dev = getenv("CORD_IC_SHM_DEV");
        int oflags;
        struct stat st;
        if (dev == NULL || dev[0] == '\0') {
            dev = CORD_IC_DEFAULT_DEV;
        }
        oflags = ((write_mode != 0) ? O_RDWR : O_RDONLY) | O_CLOEXEC;
        fd = open(dev, oflags);
        if (fd < 0) {
            return (errno == ENOENT) ? CORD_ERR_NOENT : CORD_ERR_IO;
        }
        if (fstat(fd, &st) != 0) {
            rc = CORD_ERR_IO;
            goto err_close;
        }
        prot = (write_mode != 0) ? (PROT_READ | PROT_WRITE) : PROT_READ;
        if (S_ISCHR(st.st_mode)) {
            /* 字符设备无 st_size：显式尺寸或先探测目录中的 region_total_bytes */
            if (ic_region_bytes != 0u) {
                if (ic_region_bytes < CORD_IC_MIN_REGION_BYTES) {
                    rc = CORD_ERR_INVAL;
                    goto err_close;
                }
                bytes = ic_region_bytes;
                base = mmap(NULL, (size_t)bytes, prot, MAP_SHARED, fd, 0);
                if (base == MAP_FAILED) {
                    base = NULL;
                    rc = CORD_ERR_IO;
                    goto err_close;
                }
            } else {
                void* probe;
                uint32_t total;
                probe = mmap(NULL, (size_t)CORD_IC_MIN_REGION_BYTES, prot, MAP_SHARED, fd, 0);
                if (probe == MAP_FAILED) {
                    rc = CORD_ERR_IO;
                    goto err_close;
                }
                total = load_u32_at(probe, (size_t)CORD_IC_DIR_OFFSET + CORD_IC_DIR_OFF_REGION);
                (void)munmap(probe, (size_t)CORD_IC_MIN_REGION_BYTES);
                if (total < CORD_IC_MIN_REGION_BYTES) {
                    rc = CORD_ERR_CORRUPT;
                    goto err_close;
                }
                bytes = total;
                base = mmap(NULL, (size_t)bytes, prot, MAP_SHARED, fd, 0);
                if (base == MAP_FAILED) {
                    base = NULL;
                    rc = CORD_ERR_IO;
                    goto err_close;
                }
            }
        } else {
            if (st.st_size < (off_t)CORD_IC_MIN_REGION_BYTES) {
                rc = CORD_ERR_CORRUPT;
                goto err_close;
            }
            if (ic_region_bytes != 0u) {
                if (ic_region_bytes < CORD_IC_MIN_REGION_BYTES ||
                    (uint64_t)ic_region_bytes > (uint64_t)st.st_size) {
                    rc = CORD_ERR_INVAL;
                    goto err_close;
                }
                bytes = ic_region_bytes;
            } else {
                if ((uint64_t)st.st_size > 0xFFFFFFFFULL) {
                    rc = CORD_ERR_RANGE;
                    goto err_close;
                }
                bytes = (uint32_t)st.st_size;
            }
            base = mmap(NULL, (size_t)bytes, prot, MAP_SHARED, fd, 0);
            if (base == MAP_FAILED) {
                base = NULL;
                rc = CORD_ERR_IO;
                goto err_close;
            }
        }
    }

    out_map->fd = fd;
    out_map->region_base = base;
    out_map->region_bytes = bytes;
    return CORD_OK;

err_close:
    if (fd >= 0) {
        (void)close(fd);
    }
    return rc;
}

/* 校验 +0x1000 跨核目录（全只读加载 + ic 屏障） */
static int32_t parse_dir(const ic_mapping_t* map, uint64_t expected_hash, uint32_t* out_count,
                         uint64_t* out_hash) {
    uint32_t magic;
    uint32_t abi;
    uint32_t count;
    uint32_t region_total;
    uint64_t hash;

    cord_barrier_ic_load();
    magic = load_u32_at(map->region_base, (size_t)CORD_IC_DIR_OFFSET + CORD_IC_DIR_OFF_MAGIC);
    if (magic != CORD_IC_DIR_MAGIC) {
        return CORD_ERR_CORRUPT;
    }
    abi = load_u32_at(map->region_base, (size_t)CORD_IC_DIR_OFFSET + CORD_IC_DIR_OFF_ABI);
    if ((abi >> 16) != CORD_ABI_MAJOR) {
        return CORD_ERR_ABI_MISMATCH;
    }
    count = load_u32_at(map->region_base, (size_t)CORD_IC_DIR_OFFSET + CORD_IC_DIR_OFF_COUNT);
    if (count > CORD_IC_DIR_MAX_ENTRIES) {
        return CORD_ERR_CORRUPT;
    }
    region_total = load_u32_at(map->region_base, (size_t)CORD_IC_DIR_OFFSET + CORD_IC_DIR_OFF_REGION);
    if (region_total != 0u && region_total > map->region_bytes) {
        return CORD_ERR_CORRUPT;
    }
    hash = load_u64_at(map->region_base, (size_t)CORD_IC_DIR_OFFSET + CORD_IC_DIR_OFF_HASH);
    if (expected_hash != 0ULL && expected_hash != hash) {
        return CORD_ERR_LAYOUT_MISMATCH;
    }
    cord_barrier_ic_load();
    *out_count = count;
    *out_hash = hash;
    return CORD_OK;
}

void ic_shm_close(ic_mapping_t* m) {
    if (m == NULL) {
        return;
    }
    if (m->fd >= 0 && m->region_base != NULL) {
        (void)munmap(m->region_base, (size_t)m->region_bytes);
        (void)close(m->fd);
    }
    memset(m, 0, sizeof(*m));
    m->fd = -1;
}

int32_t ic_shm_open_safety(int write_mode, uint64_t ic_base_addr, uint32_t ic_region_bytes,
                           uint64_t expected_ic_layout_hash, ic_mapping_t* out_map) {
    ic_mapping_t map;
    uint32_t count = 0u;
    uint32_t page_off;
    uint32_t page_bytes;
    uint64_t hash = 0ULL;
    int32_t rc;

    if (out_map == NULL) {
        return CORD_ERR_INVAL;
    }
    memset(&map, 0, sizeof(map));
    map.fd = -1;
    rc = map_region(write_mode, ic_base_addr, ic_region_bytes, &map);
    if (rc != CORD_OK) {
        return rc;
    }
    rc = parse_dir(&map, expected_ic_layout_hash, &count, &hash);
    if (rc != CORD_OK) {
        goto err_out;
    }
    page_off = load_u32_at(map.region_base, (size_t)CORD_IC_DIR_OFFSET + CORD_IC_DIR_OFF_SAFETY_OFF);
    page_bytes = load_u32_at(map.region_base, (size_t)CORD_IC_DIR_OFFSET + CORD_IC_DIR_OFF_SAFETY_LEN);
    if (page_off < CORD_IC_DATA_MIN_OFFSET || page_bytes != CORD_SAFETY_PAGE_BYTES ||
        (uint64_t)page_off + (uint64_t)page_bytes > (uint64_t)map.region_bytes) {
        rc = CORD_ERR_CORRUPT;
        goto err_out;
    }
    map.entry_ptr = (void*)((uint8_t*)map.region_base + (size_t)page_off);
    map.entry_bytes = page_bytes;
    map.ic_layout_hash = hash;
    *out_map = map;
    return CORD_OK;

err_out:
    ic_shm_close(&map);
    return rc;
}

int32_t ic_shm_open_entry(const char* name, uint32_t expected_kind, int write_mode, uint64_t ic_base_addr,
                          uint32_t ic_region_bytes, uint64_t expected_ic_layout_hash, ic_mapping_t* out_map) {
    ic_mapping_t map;
    uint32_t count = 0u;
    uint32_t i;
    uint32_t matched = 0u;
    uint64_t hash = 0ULL;
    int32_t rc;

    if (name == NULL || out_map == NULL) {
        return CORD_ERR_INVAL;
    }
    memset(&map, 0, sizeof(map));
    map.fd = -1;
    rc = map_region(write_mode, ic_base_addr, ic_region_bytes, &map);
    if (rc != CORD_OK) {
        return rc;
    }
    rc = parse_dir(&map, expected_ic_layout_hash, &count, &hash);
    if (rc != CORD_OK) {
        goto err_out;
    }
    for (i = 0u; i < count; ++i) {
        size_t ent_off = (size_t)CORD_IC_DIR_OFFSET + (size_t)CORD_IC_DIR_OFF_ENTRIES +
                         (size_t)i * (size_t)CORD_IC_ENT_BYTES;
        uint32_t kind;
        uint32_t off_v;
        uint32_t size_v;
        char ename[CORD_NAME_MAX_BYTES];

        kind = load_u32_at(map.region_base, ent_off + CORD_IC_ENT_OFF_KIND);
        if (kind != expected_kind) {
            continue;
        }
        read_name(ename, map.region_base, ent_off + CORD_IC_ENT_OFF_NAME);
        if (strcmp(ename, name) != 0) {
            continue;
        }
        off_v = load_u32_at(map.region_base, ent_off + CORD_IC_ENT_OFF_OFFSET);
        size_v = load_u32_at(map.region_base, ent_off + CORD_IC_ENT_OFF_SIZE);
        if (off_v < CORD_IC_DATA_MIN_OFFSET || size_v == 0u ||
            (uint64_t)off_v + (uint64_t)size_v > (uint64_t)map.region_bytes) {
            rc = CORD_ERR_CORRUPT;
            goto err_out;
        }
        map.entry_ptr = (void*)((uint8_t*)map.region_base + (size_t)off_v);
        map.entry_bytes = size_v;
        map.ic_layout_hash = hash;
        matched = 1u;
        break;
    }
    if (matched == 0u) {
        rc = CORD_ERR_NOENT;
        goto err_out;
    }
    *out_map = map;
    return CORD_OK;

err_out:
    ic_shm_close(&map);
    return rc;
}

#endif /* CONFIG_CORD_IC_SHM */
