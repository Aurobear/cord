/**
 * @file manifest_sync.c
 * @brief 跨板 manifest 分片原子写入：先持独立锁文件字节 0 OFD 写锁，再 tmp+fsync+rename。
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "manifest_sync.h"

#include "cord/wire.h"

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

#define CORD_LINKD_PATH_MAX 512u
#define CORD_MANIFEST_MAX_PAYLOAD (64u * 1024u)
#define CORD_MANIFEST_CACHE_SLOTS 32u
#define CORD_MANIFEST_ORIGIN_MAX 64u

typedef struct manifest_cache_entry_s {
    uint32_t valid;
    uint32_t crc;
    char origin[CORD_MANIFEST_ORIGIN_MAX + 1u];
} manifest_cache_entry_t;

static manifest_cache_entry_t g_manifest_cache[CORD_MANIFEST_CACHE_SLOTS];
static uint32_t g_manifest_cache_next = 0u;

static int origin_valid(const char* origin) {
    size_t i;
    size_t len;
    if (origin == NULL) {
        return 0;
    }
    len = strlen(origin);
    if (len == 0u || len > CORD_MANIFEST_ORIGIN_MAX) {
        return 0;
    }
    if (origin[0] == '.') {
        return 0;
    }
    for (i = 0u; i < len; ++i) {
        char c = origin[i];
        int ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' ||
                 c == '-' || c == '.';
        if (ok == 0) {
            return 0;
        }
    }
    return 1;
}

static int32_t mkdir_p(const char* path) {
    char buf[CORD_LINKD_PATH_MAX];
    size_t len;
    size_t i;

    if (path == NULL) {
        return CORD_ERR_INVAL;
    }
    len = strlen(path);
    if (len == 0u || len >= sizeof(buf)) {
        return CORD_ERR_RANGE;
    }
    memcpy(buf, path, len + 1u);
    for (i = 1u; i < len; ++i) {
        if (buf[i] == '/') {
            buf[i] = '\0';
            if (mkdir(buf, 0755) != 0 && errno != EEXIST) {
                return CORD_ERR_IO;
            }
            buf[i] = '/';
        }
    }
    if (mkdir(buf, 0755) != 0 && errno != EEXIST) {
        return CORD_ERR_IO;
    }
    return CORD_OK;
}

static int32_t write_all(int fd, const uint8_t* data, uint32_t bytes) {
    uint32_t off = 0u;
    while (off < bytes) {
        ssize_t n = write(fd, data + off, (size_t)(bytes - off));
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            return CORD_ERR_IO;
        }
        if (n == 0) {
            return CORD_ERR_IO;
        }
        off += (uint32_t)n;
    }
    return CORD_OK;
}

static int32_t acquire_ofd_lock(int fd) {
    struct flock fl;
    uint32_t attempt;

    memset(&fl, 0, sizeof(fl));
    fl.l_type = F_WRLCK;
    fl.l_whence = SEEK_SET;
    fl.l_start = 0;
    fl.l_len = 1;
    for (attempt = 0u; attempt < 100u; ++attempt) {
        if (fcntl(fd, F_OFD_SETLK, &fl) == 0) {
            return CORD_OK;
        }
        if (errno != EAGAIN && errno != EACCES && errno != EINTR) {
            return CORD_ERR_IO;
        }
        {
            struct timespec ts;
            ts.tv_sec = 0;
            ts.tv_nsec = 1000000L;
            (void)nanosleep(&ts, NULL);
        }
    }
    return CORD_ERR_BUSY;
}

static void release_ofd_lock(int fd) {
    struct flock fl;
    memset(&fl, 0, sizeof(fl));
    fl.l_type = F_UNLCK;
    fl.l_whence = SEEK_SET;
    fl.l_start = 0;
    fl.l_len = 1;
    (void)fcntl(fd, F_OFD_SETLK, &fl);
}

static int32_t fill_paths(const char* root, const char* origin, char* lock_path, size_t lock_cap,
                          char* dir_path, size_t dir_cap, char* final_path, size_t final_cap, char* tmp_path,
                          size_t tmp_cap) {
    int n;
    n = snprintf(lock_path, lock_cap, "%s/locks/manifest.%s.lock", root, origin);
    if (n < 0 || (size_t)n >= lock_cap) {
        return CORD_ERR_RANGE;
    }
    n = snprintf(dir_path, dir_cap, "%s/manifest.d", root);
    if (n < 0 || (size_t)n >= dir_cap) {
        return CORD_ERR_RANGE;
    }
    n = snprintf(final_path, final_cap, "%s/manifest.d/%s.json", root, origin);
    if (n < 0 || (size_t)n >= final_cap) {
        return CORD_ERR_RANGE;
    }
    n = snprintf(tmp_path, tmp_cap, "%s/manifest.d/.%s.json.tmp.%ld", root, origin, (long)getpid());
    if (n < 0 || (size_t)n >= tmp_cap) {
        return CORD_ERR_RANGE;
    }
    return CORD_OK;
}

static int cache_lookup(const char* origin, uint32_t crc) {
    uint32_t i;
    for (i = 0u; i < CORD_MANIFEST_CACHE_SLOTS; ++i) {
        if (g_manifest_cache[i].valid != 0u && strcmp(g_manifest_cache[i].origin, origin) == 0) {
            return (g_manifest_cache[i].crc == crc) ? 1 : 0;
        }
    }
    return 0;
}

static void cache_store(const char* origin, uint32_t crc) {
    uint32_t i;
    uint32_t slot = CORD_MANIFEST_CACHE_SLOTS;
    for (i = 0u; i < CORD_MANIFEST_CACHE_SLOTS; ++i) {
        if (g_manifest_cache[i].valid != 0u && strcmp(g_manifest_cache[i].origin, origin) == 0) {
            slot = i;
            break;
        }
    }
    if (slot == CORD_MANIFEST_CACHE_SLOTS) {
        slot = g_manifest_cache_next % CORD_MANIFEST_CACHE_SLOTS;
        g_manifest_cache_next = (slot + 1u) % CORD_MANIFEST_CACHE_SLOTS;
    }
    memset(&g_manifest_cache[slot], 0, sizeof(g_manifest_cache[slot]));
    g_manifest_cache[slot].valid = 1u;
    g_manifest_cache[slot].crc = crc;
    (void)snprintf(g_manifest_cache[slot].origin, sizeof(g_manifest_cache[slot].origin), "%s", origin);
}

CORD_NODISCARD int32_t linkd_manifest_write_shard(const char* runtime_root, const char* origin_node,
                                                  const void* payload, uint32_t payload_bytes) {
    char lock_path[CORD_LINKD_PATH_MAX];
    char dir_path[CORD_LINKD_PATH_MAX];
    char final_path[CORD_LINKD_PATH_MAX];
    char tmp_path[CORD_LINKD_PATH_MAX];
    char locks_dir[CORD_LINKD_PATH_MAX];
    int lock_fd = -1;
    int tmp_fd = -1;
    int32_t rc;
    uint32_t crc;
    int n;

    if (runtime_root == NULL || runtime_root[0] == '\0' || payload == NULL || payload_bytes == 0u ||
        payload_bytes > CORD_MANIFEST_MAX_PAYLOAD || origin_valid(origin_node) == 0) {
        return CORD_ERR_INVAL;
    }
    rc = fill_paths(runtime_root, origin_node, lock_path, sizeof(lock_path), dir_path, sizeof(dir_path),
                    final_path, sizeof(final_path), tmp_path, sizeof(tmp_path));
    if (rc != CORD_OK) {
        return rc;
    }
    crc = cord_wire_crc32c(payload, (size_t)payload_bytes);
    if (cache_lookup(origin_node, crc) != 0 && access(final_path, F_OK) == 0) {
        return CORD_OK;
    }
    if (mkdir_p(runtime_root) != CORD_OK) {
        return CORD_ERR_IO;
    }
    n = snprintf(locks_dir, sizeof(locks_dir), "%s/locks", runtime_root);
    if (n < 0 || (size_t)n >= sizeof(locks_dir)) {
        return CORD_ERR_RANGE;
    }
    if (mkdir_p(locks_dir) != CORD_OK || mkdir_p(dir_path) != CORD_OK) {
        return CORD_ERR_IO;
    }
    lock_fd = open(lock_path, O_RDWR | O_CREAT | O_CLOEXEC, 0660);
    if (lock_fd < 0) {
        rc = CORD_ERR_IO;
        goto err_out;
    }
    (void)fchmod(lock_fd, 0660);
    rc = acquire_ofd_lock(lock_fd);
    if (rc != CORD_OK) {
        goto err_out;
    }
    tmp_fd = open(tmp_path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (tmp_fd < 0) {
        rc = CORD_ERR_IO;
        goto err_unlock;
    }
    rc = write_all(tmp_fd, (const uint8_t*)payload, payload_bytes);
    if (rc != CORD_OK) {
        goto err_tmp;
    }
    if (fsync(tmp_fd) != 0) {
        rc = CORD_ERR_IO;
        goto err_tmp;
    }
    if (close(tmp_fd) != 0) {
        tmp_fd = -1;
        rc = CORD_ERR_IO;
        goto err_tmp;
    }
    tmp_fd = -1;
    if (rename(tmp_path, final_path) != 0) {
        rc = CORD_ERR_IO;
        goto err_tmp;
    }
    cache_store(origin_node, crc);
    release_ofd_lock(lock_fd);
    (void)close(lock_fd);
    return CORD_OK;

err_tmp:
    if (tmp_fd >= 0) {
        (void)close(tmp_fd);
    }
    (void)unlink(tmp_path);
err_unlock:
    release_ofd_lock(lock_fd);
err_out:
    if (lock_fd >= 0) {
        (void)close(lock_fd);
    }
    return rc;
}
