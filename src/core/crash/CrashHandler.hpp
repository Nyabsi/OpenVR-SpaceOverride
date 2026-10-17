// SPDX-License-Identifier: AGPL-3.0-only

#pragma once

#ifndef __linux
#include <windows.h>
#endif

class CrashHandler {
public:
    explicit CrashHandler();

    auto Initialize() -> void;
    auto Destroy() -> void;
private:
#ifndef __linux
    static auto WINAPI OnException(EXCEPTION_POINTERS* info) -> LONG;
    static auto OnAbort(int signal_number) -> void;
#else
    static auto OnSignal(int signal_number) -> void;

    static char report_path_[1024];
    static char signal_stack_[65536];
#endif
};
