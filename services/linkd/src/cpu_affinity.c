/**
 * @file cpu_affinity.c
 * @brief 非隔离核亲和绑定与 /proc/self/task/<tid>/status 线程核位图自检。
 */

#include "linkd_core.h"

#include <dirent.h>
#include <errno.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t mask_words(void) { return CORD_LINKD_CPUS_WORDS; }

static int mask_empty(const cord_linkd_cpumask_t* m) {
    uint32_t i;
    if (m == NULL) {
        return 1;
    }
    for (i = 0u; i < mask_words(); ++i) {
        if (m->words[i] != 0u) {
            return 0;
        }
    }
    return 1;
}

static int mask_intersects(const cord_linkd_cpumask_t* a, const cord_linkd_cpumask_t* b) {
    uint32_t i;
    if (a == NULL || b == NULL) {
        return 0;
    }
    for (i = 0u; i < mask_words(); ++i) {
        if ((a->words[i] & b->words[i]) != 0u) {
            return 1;
        }
    }
    return 0;
}

static void mask_set(cord_linkd_cpumask_t* m, uint32_t cpu) {
    uint32_t word = cpu / 64u;
    uint32_t bit = cpu % 64u;
    if (word < mask_words()) {
        m->words[word] |= (1ULL << bit);
    }
}

static int parse_cpu_list(const char* text, cord_linkd_cpumask_t* out) {
    const char* p = text;
    int parsed_any = 0;
    memset(out->words, 0, sizeof(out->words));
    if (text == NULL) {
        return -1;
    }
    while (*p != '\0' && *p != '\n' && *p != '\r') {
        unsigned long a = 0u;
        unsigned long b = 0u;
        char* end = NULL;
        if (*p < '0' || *p > '9') {
            if (*p == ',' || *p == ' ' || *p == '\t') {
                ++p;
                continue;
            }
            return -1;
        }
        a = strtoul(p, &end, 10);
        if (end == p) {
            return -1;
        }
        p = end;
        if (*p == '-') {
            ++p;
            b = strtoul(p, &end, 10);
            if (end == p) {
                return -1;
            }
            p = end;
        } else {
            b = a;
        }
        if (a > b || b >= (unsigned long)(mask_words() * 64u)) {
            return -1;
        }
        parsed_any = 1;
        {
            unsigned long cpu;
            for (cpu = a; cpu <= b; ++cpu) {
                mask_set(out, (uint32_t)cpu);
            }
        }
        if (*p == ',') {
            ++p;
        } else if (*p == '\0' || *p == '\n' || *p == '\r') {
            break;
        } else if (*p == ' ' || *p == '\t') {
            ++p;
        } else {
            return -1;
        }
    }
    return (parsed_any != 0) ? 0 : -1;
}

static int thread_allowed_mask(const char* task_dir, const char* tid, cord_linkd_cpumask_t* out) {
    char path[256];
    FILE* fp;
    char line[512];
    int found = 0;

    if (snprintf(path, sizeof(path), "/proc/self/task/%s/status", tid) >= (int)sizeof(path)) {
        return -1;
    }
    fp = fopen(path, "r");
    if (fp == NULL) {
        return -1;
    }
    while (fgets(line, sizeof(line), fp) != NULL) {
        if (strncmp(line, "Cpus_allowed_list:", 18) == 0) {
            const char* p = line + 18;
            while (*p == ' ' || *p == '\t') {
                ++p;
            }
            if (parse_cpu_list(p, out) == 0) {
                found = 1;
            }
            break;
        }
    }
    (void)fclose(fp);
    (void)task_dir;
    return found ? 0 : -1;
}

static int scan_threads(const cord_linkd_cpumask_t* isolated_mask, uint32_t* out_offenders,
                        cpu_set_t* pin_set) {
    DIR* dir;
    struct dirent* ent;
    uint32_t offenders = 0u;
    int pinned = 0;

    dir = opendir("/proc/self/task");
    if (dir == NULL) {
        if (out_offenders != NULL) {
            *out_offenders = 0u;
        }
        return -1;
    }
    while ((ent = readdir(dir)) != NULL) {
        cord_linkd_cpumask_t allowed;
        if (strcmp(ent->d_name, ".") == 0 || strcmp(ent->d_name, "..") == 0) {
            continue;
        }
        if (pin_set != NULL) {
            int tid = atoi(ent->d_name);
            if (tid <= 0) {
                (void)closedir(dir);
                return -1;
            }
            if (sched_setaffinity((pid_t)tid, sizeof(cpu_set_t), pin_set) != 0 && errno != ESRCH) {
                (void)closedir(dir);
                return -1;
            }
            pinned = 1;
        }
        if (isolated_mask == NULL || mask_empty(isolated_mask) != 0) {
            continue;
        }
        memset(&allowed, 0, sizeof(allowed));
        if (thread_allowed_mask("/proc/self/task", ent->d_name, &allowed) != 0) {
            (void)closedir(dir);
            return -1;
        }
        if (mask_intersects(&allowed, isolated_mask) != 0) {
            offenders += 1u;
        }
    }
    (void)closedir(dir);
    (void)pinned;
    if (out_offenders != NULL) {
        *out_offenders = offenders;
    }
    return 0;
}

static int mask_to_cpu_set(const cord_linkd_cpumask_t* mask, cpu_set_t* set) {
    uint32_t i;
    CPU_ZERO(set);
    for (i = 0u; i < mask_words() * 64u; ++i) {
        uint32_t word = i / 64u;
        uint32_t bit = i % 64u;
        if ((mask->words[word] & (1ULL << bit)) != 0ULL) {
            if (i >= (uint32_t)CPU_SETSIZE) {
                return -1;
            }
            CPU_SET((size_t)i, set);
        }
    }
    return 0;
}

CORD_NODISCARD int32_t linkd_pin_and_verify_cpus(const cord_linkd_cpumask_t* housekeeping_mask,
                                                 const cord_linkd_cpumask_t* isolated_mask) {
    cpu_set_t set;
    struct sched_param sp;
    uint32_t offenders = 0u;

    if (housekeeping_mask == NULL || mask_empty(housekeeping_mask) != 0) {
        return CORD_ERR_INVAL;
    }
    if (isolated_mask != NULL && mask_intersects(housekeeping_mask, isolated_mask) != 0) {
        return CORD_ERR_INVAL;
    }
    if (mask_to_cpu_set(housekeeping_mask, &set) != 0) {
        return CORD_ERR_RANGE;
    }
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = 0;
    if (sched_setscheduler(0, SCHED_OTHER, &sp) != 0) {
        return CORD_ERR_PERM;
    }
    if (sched_setaffinity(0, sizeof(cpu_set_t), &set) != 0) {
        return CORD_ERR_PERM;
    }
    if (scan_threads(NULL, &offenders, &set) != 0) {
        return CORD_ERR_IO;
    }
    if (scan_threads(isolated_mask, &offenders, NULL) != 0) {
        return CORD_ERR_IO;
    }
    if (offenders != 0u) {
        return CORD_ERR_PERM;
    }
    return CORD_OK;
}

CORD_NODISCARD int32_t linkd_verify_threads_avoid_isolated(const cord_linkd_cpumask_t* isolated_mask,
                                                           uint32_t* out_offenders) {
    uint32_t offenders = 0u;
    if (isolated_mask == NULL) {
        return CORD_ERR_INVAL;
    }
    if (out_offenders != NULL) {
        *out_offenders = 0u;
    }
    if (scan_threads(isolated_mask, &offenders, NULL) != 0) {
        return CORD_ERR_IO;
    }
    if (out_offenders != NULL) {
        *out_offenders = offenders;
    }
    return (offenders == 0u) ? CORD_OK : CORD_ERR_PERM;
}
