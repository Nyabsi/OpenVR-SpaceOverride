// SPDX-License-Identifier: AGPL-3.0-only

#include "CrashHandler.hpp"

#include <execinfo.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include <SDL3/SDL.h>

#include <config.hpp>

static constexpr int Crash_Signals[] = { SIGSEGV, SIGBUS, SIGILL, SIGFPE, SIGABRT };

char CrashHandler::report_path_[1024] = {};
char CrashHandler::signal_stack_[65536] = {};

CrashHandler::CrashHandler()
{
}

auto CrashHandler::Initialize() -> void
{
    char* directory = SDL_GetPrefPath("Nyabsi", APP_NAME);
    if (directory != nullptr) {
        snprintf(report_path_, sizeof(report_path_), "%scrash.txt", directory);
        SDL_free(directory);
    }

    void* frame = {};
    backtrace(&frame, 1);

    stack_t stack = {};
    stack.ss_sp = signal_stack_;
    stack.ss_size = sizeof(signal_stack_);
    sigaltstack(&stack, nullptr);

    struct sigaction action = {};
    action.sa_handler = OnSignal;
    action.sa_flags = SA_ONSTACK | SA_RESETHAND;
    sigemptyset(&action.sa_mask);

    for (int signal_number : Crash_Signals) {
        sigaction(signal_number, &action, nullptr);
    }
}

auto CrashHandler::Destroy() -> void
{
    for (int signal_number : Crash_Signals) {
        signal(signal_number, SIG_DFL);
    }
}

auto CrashHandler::OnSignal(int signal_number) -> void
{
    auto write_text = [](int fd, const char* text) {
        [[maybe_unused]] auto written = write(fd, text, strlen(text));
    };

    const char* reason = {};

    switch (signal_number)
    {
    case SIGSEGV:
    case SIGBUS:
        reason = "invalid memory access";
        break;
    case SIGILL:
        reason = "illegal instruction";
        break;
    case SIGFPE:
        reason = "arithmetic error";
        break;
    default:
        reason = "aborted";
        break;
    }

    int fd = open(report_path_, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd >= 0) {
        write_text(fd, APP_NAME " has crashed (");
        write_text(fd, reason);
        write_text(fd, ").\n\nPlease include this file when reporting the problem.\n\nBacktrace:\n");

        void* frames[64] = {};
        int frame_count = backtrace(frames, 64);
        backtrace_symbols_fd(frames, frame_count, fd);

        close(fd);

        pid_t pid = fork();
        if (pid == 0) {
            execlp("xdg-open", "xdg-open", report_path_, static_cast<char*>(nullptr));
            _exit(EXIT_FAILURE);
        }

        // give xdg-open up to 5 seconds to hand the file over before the process (and its container) goes away.
        timespec interval = { 0, 100'000'000 };
        for (int i = 0; pid > 0 && i < 50 && waitpid(pid, nullptr, WNOHANG) == 0; ++i) {
            nanosleep(&interval, nullptr);
        }
    }

    raise(signal_number);
}
