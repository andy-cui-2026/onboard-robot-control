// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

#define _GNU_SOURCE
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

static atomic_int synchronizations;
static atomic_flag preload_paused = ATOMIC_FLAG_INIT;

static const char *test_phase(int fd)
{
    const char *armed = getenv("REFERENCE_WAL_ARM");
    if (armed == NULL || access(armed, F_OK) != 0) {
        return NULL;
    }
    char descriptor[64];
    char path[1024] = {0};
    snprintf(descriptor, sizeof descriptor, "/proc/self/fd/%d", fd);
    if (readlink(descriptor, path, sizeof path - 1) < 0 ||
        strstr(path, "/control.sqlite-wal") == NULL) {
        return NULL;
    }
    return getenv("REFERENCE_WAL_PHASE");
}

static void pause_at(const char *phase, struct timespec delay)
{
    fprintf(stderr, "REFERENCE_WAL_PAUSED %s\n", phase);
    nanosleep(&delay, NULL);
}

static int sync_wal(int fd, long operation)
{
    int result = syscall(operation, fd);
    const char *phase = test_phase(fd);
    if (result == 0 && phase != NULL) {
        int count = atomic_fetch_add(&synchronizations, 1) + 1;
        if ((count == 1 && strcmp(phase, "registered") == 0) ||
            (count == 2 && strcmp(phase, "intent") == 0)) {
            pause_at(phase, (struct timespec){2, 0});
        } else if (count == 2 && strcmp(phase, "delay") == 0) {
            pause_at(phase, (struct timespec){0, 500000000});
        } else if (count == 2 && strcmp(phase, "hold-withdrawn") == 0) {
            pause_at(phase, (struct timespec){0, 175000000});
        }
    }
    return result;
}

static ssize_t write_wal(int fd, const void *bytes, size_t size, off64_t offset)
{
    const char *phase = test_phase(fd);
    if (phase != NULL && strcmp(phase, "published") == 0 &&
        atomic_load(&synchronizations) == 2) {
        pause_at(phase, (struct timespec){2, 0});
    }
    return syscall(SYS_pwrite64, fd, bytes, size, offset);
}

int fsync(int fd) { return sync_wal(fd, SYS_fsync); }
int fdatasync(int fd) { return sync_wal(fd, SYS_fdatasync); }
ssize_t pwrite(int fd, const void *bytes, size_t size, off_t offset)
{
    return write_wal(fd, bytes, size, offset);
}
ssize_t pwrite64(int fd, const void *bytes, size_t size, off64_t offset)
{
    return write_wal(fd, bytes, size, offset);
}

ssize_t write(int fd, const void *bytes, size_t size)
{
    const unsigned char *frame = bytes;
    const char *phase = getenv("REFERENCE_WAL_PHASE");
    const char *armed = getenv("REFERENCE_WAL_ARM");
    if (size >= 9 && frame[0] == 255 && frame[1] == 255 &&
        frame[4] == 0x83 && frame[5] == 42 &&
        phase != NULL && strcmp(phase, "hold-disconnect") == 0 &&
        armed != NULL && access(armed, F_OK) == 0 &&
        !atomic_flag_test_and_set(&preload_paused)) {
        static const char marker[] = "FLEET_PRELOAD_PAUSED\n";
        syscall(SYS_write, STDERR_FILENO, marker, sizeof marker - 1);
        nanosleep(&(struct timespec){0, 65000000}, NULL);
    }
    return syscall(SYS_write, fd, bytes, size);
}
