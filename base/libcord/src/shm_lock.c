/**
 * @file shm_lock.c
 * @brief 持久锁文件 F_OFD_SETLK 分字节锁底层实现。
 *
 * 唯一职责：打开永不 unlink 的锁文件，提供按字节区间的 OFD 独占加锁、
 * 解锁与持有探测。零堆分配、零可变全局单例。
 */

#include "internal.h"

#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

int32_t lock_open_file(const char* lock_path, int* out_fd) {
    int fd;
    if (lock_path == NULL || out_fd == NULL) {
        return CORD_ERR_INVAL;
    }
    fd = open(lock_path, O_RDWR | O_CREAT | O_CLOEXEC,
              S_IRUSR | S_IWUSR | S_IRGRP | S_IWGRP | S_IROTH | S_IWOTH);
    if (fd < 0) {
        return errno_to_rc(errno);
    }
    if (fchmod(fd, (mode_t)0660) != 0 && errno != EPERM) {
        int saved = errno;
        (void)close(fd);
        return errno_to_rc(saved);
    }
    *out_fd = fd;
    return CORD_OK;
}

int32_t lock_try_range(int lock_fd, off_t start, off_t len) {
    struct flock fl;
    if (lock_fd < 0) {
        return CORD_ERR_INVAL;
    }
    memset(&fl, 0, sizeof(fl));
    fl.l_type = F_WRLCK;
    fl.l_whence = SEEK_SET;
    fl.l_start = start;
    fl.l_len = len;
    if (fcntl(lock_fd, F_OFD_SETLK, &fl) != 0) {
        if (errno == EACCES || errno == EAGAIN) {
            return CORD_ERR_BUSY;
        }
        return CORD_ERR_IO;
    }
    return CORD_OK;
}

int32_t lock_unlock_range(int lock_fd, off_t start, off_t len) {
    struct flock fl;
    if (lock_fd < 0) {
        return CORD_ERR_INVAL;
    }
    memset(&fl, 0, sizeof(fl));
    fl.l_type = F_UNLCK;
    fl.l_whence = SEEK_SET;
    fl.l_start = start;
    fl.l_len = len;
    if (fcntl(lock_fd, F_OFD_SETLK, &fl) != 0) {
        return CORD_ERR_IO;
    }
    return CORD_OK;
}

int32_t lock_is_held(int lock_fd, off_t start, off_t len) {
    struct flock fl;
    if (lock_fd < 0) {
        return CORD_ERR_INVAL;
    }
    memset(&fl, 0, sizeof(fl));
    fl.l_type = F_WRLCK;
    fl.l_whence = SEEK_SET;
    fl.l_start = start;
    fl.l_len = len;
    if (fcntl(lock_fd, F_OFD_GETLK, &fl) != 0) {
        return CORD_ERR_IO;
    }
    return (fl.l_type == F_UNLCK) ? 0 : 1;
}
