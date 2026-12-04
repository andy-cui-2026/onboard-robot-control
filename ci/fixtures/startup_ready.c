// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

#define _POSIX_C_SOURCE 200809L
#include <dlfcn.h>
#include <errno.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

static _Atomic int stdout_paused;

static void pause_startup(const char *entered, const char *resume, char phase) {
    ssize_t (*real_write)(int fd, const void *buffer, size_t size) = dlsym(RTLD_NEXT, "write");
    char token;
    if (real_write(atoi(entered), &phase, 1) != 1 || read(atoi(resume), &token, 1) != 1) {
        _exit(91);
    }
}

ssize_t write(int fd, const void *buffer, size_t size) {
    ssize_t (*real_write)(int fd, const void *buffer, size_t size) = dlsym(RTLD_NEXT, "write");
    const char *entered = getenv("FIXTURE_READY_STDOUT_ENTERED_FD");
    const char *resume = getenv("FIXTURE_READY_STDOUT_RESUME_FD");
    if (fd == STDOUT_FILENO && entered != NULL && resume != NULL &&
            atomic_exchange_explicit(&stdout_paused, 1, memory_order_relaxed) == 0) {
        pause_startup(entered, resume, 'W');
    }
    return real_write(fd, buffer, size);
}

int sigtimedwait(const sigset_t *set, siginfo_t *info, const struct timespec *timeout) {
    static _Atomic int stop_poll_paused;
    int (*real_wait)(const sigset_t *, siginfo_t *, const struct timespec *) =
        dlsym(RTLD_NEXT, "sigtimedwait");
    int result = real_wait(set, info, timeout);
    int error = errno;
    const char *entered = getenv("FIXTURE_READY_STDOUT_ENTERED_FD");
    const char *resume = getenv("FIXTURE_READY_STDOUT_RESUME_FD");
    if (result == -1 && error == EAGAIN && timeout != NULL &&
            timeout->tv_sec == 0 && timeout->tv_nsec == 0 &&
            entered != NULL && resume != NULL && getenv("FIXTURE_READY_PAUSE_STOP_POLL") != NULL &&
            atomic_load_explicit(&stdout_paused, memory_order_relaxed) == 1 &&
            atomic_exchange_explicit(&stop_poll_paused, 1, memory_order_relaxed) == 0) {
        pause_startup(entered, resume, 'S');
    }
    errno = error;
    return result;
}

ssize_t sendto(int fd, const void *buffer, size_t size, int flags,
               const struct sockaddr *address, socklen_t length) {
    ssize_t (*send)(int, const void *, size_t, int, const struct sockaddr *, socklen_t) =
        dlsym(RTLD_NEXT, "sendto");
    ssize_t written = send(fd, buffer, size, flags, address, length);
    const char ready[] = "READY=1\n";
    if (written >= (ssize_t)(sizeof(ready) - 1) && memcmp(buffer, ready, sizeof(ready) - 1) == 0) {
        struct timespec delay = {.tv_sec = 1, .tv_nsec = 500000000};
        while (nanosleep(&delay, &delay) != 0 && errno == EINTR) {}
    }
    return written;
}
