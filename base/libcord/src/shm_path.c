/**
 * @file shm_path.c
 * @brief 运行时目录创建与 SHM / 锁文件路径一一映射实现。
 *
 * 唯一职责：读取 CORD_RUNTIME_DIR（默认 /run/cord），递归创建 shm/ 与 locks/
 * 目录，并把 INV-17 名称映射为确定性的 shm 路径、锁路径与 ic_svc 锁路径。
 * 零堆分配、零可变全局单例。
 */

#include "internal.h"

#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>

static int32_t mkdir_p(const char* path) {
    char buf[CORD_PATH_MAX_BYTES];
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
            if (buf[0] != '\0') {
                if (mkdir(buf, S_IRWXU | S_IRGRP | S_IXGRP | S_IROTH | S_IXOTH) != 0 && errno != EEXIST) {
                    return CORD_ERR_IO;
                }
            }
            buf[i] = '/';
        }
    }
    if (mkdir(buf, S_IRWXU | S_IRGRP | S_IXGRP | S_IROTH | S_IXOTH) != 0 && errno != EEXIST) {
        return CORD_ERR_IO;
    }
    return CORD_OK;
}

int32_t path_ensure_runtime_dirs(char* out_root, size_t root_cap) {
    const char* env;
    char root[CORD_PATH_MAX_BYTES];
    char sub[CORD_PATH_MAX_BYTES];
    size_t len;
    int n;
    int32_t rc;

    if (out_root == NULL || root_cap == 0u) {
        return CORD_ERR_INVAL;
    }
    env = getenv("CORD_RUNTIME_DIR");
    if (env == NULL || env[0] == '\0') {
        env = "/run/cord";
    }
    len = strlen(env);
    if (len == 0u || len >= sizeof(root)) {
        return CORD_ERR_RANGE;
    }
    if (len >= root_cap) {
        return CORD_ERR_RANGE;
    }
    memcpy(root, env, len + 1u);

    rc = mkdir_p(root);
    if (rc != CORD_OK) {
        return rc;
    }
    n = snprintf(sub, sizeof(sub), "%s/shm", root);
    if (n < 0 || (size_t)n >= sizeof(sub)) {
        return CORD_ERR_RANGE;
    }
    rc = mkdir_p(sub);
    if (rc != CORD_OK) {
        return rc;
    }
    n = snprintf(sub, sizeof(sub), "%s/locks", root);
    if (n < 0 || (size_t)n >= sizeof(sub)) {
        return CORD_ERR_RANGE;
    }
    rc = mkdir_p(sub);
    if (rc != CORD_OK) {
        return rc;
    }
    memcpy(out_root, root, len + 1u);
    return CORD_OK;
}

static int32_t build_runtime_path(const char* name, const char* subdir, const char* prefix,
                                  const char* suffix, char* out_path, size_t cap) {
    char root[CORD_PATH_MAX_BYTES];
    char rel[CORD_NAME_MAX_BYTES];
    size_t len;
    size_t i;
    size_t j = 0u;
    int n;
    int32_t rc;

    if (name == NULL || subdir == NULL || prefix == NULL || suffix == NULL) {
        return CORD_ERR_INVAL;
    }
    if (out_path == NULL || cap == 0u) {
        return CORD_ERR_INVAL;
    }
    rc = name_validate(name);
    if (rc != CORD_OK) {
        return rc;
    }
    rc = path_ensure_runtime_dirs(root, sizeof(root));
    if (rc != CORD_OK) {
        return rc;
    }
    len = strlen(name);
    for (i = 5u; i < len; ++i) {
        char c = name[i];
        if (c == '/') {
            c = '.';
        }
        if ((j + 1u) >= sizeof(rel)) {
            return CORD_ERR_RANGE;
        }
        rel[j] = c;
        j++;
    }
    rel[j] = '\0';
    n = snprintf(out_path, cap, "%s/%s/%s%s%s", root, subdir, prefix, rel, suffix);
    if (n < 0 || (size_t)n >= cap) {
        return CORD_ERR_RANGE;
    }
    return CORD_OK;
}

int32_t path_shm(const char* name, char* out_path, size_t cap) {
    return build_runtime_path(name, "shm", "", "", out_path, cap);
}

int32_t path_lock(const char* name, char* out_path, size_t cap) {
    return build_runtime_path(name, "locks", "", ".lock", out_path, cap);
}

int32_t path_ic_svc_lock(const char* name, char* out_path, size_t cap) {
    return build_runtime_path(name, "locks", "ic_svc.", ".lock", out_path, cap);
}
