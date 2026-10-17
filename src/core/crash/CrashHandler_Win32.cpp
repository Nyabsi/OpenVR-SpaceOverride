// SPDX-License-Identifier: AGPL-3.0-only

#include "CrashHandler.hpp"

#include <windows.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>

#include <config.hpp>

CrashHandler::CrashHandler()
{
}

auto CrashHandler::Initialize() -> void
{
    SetUnhandledExceptionFilter(OnException);
    signal(SIGABRT, OnAbort);
}

auto CrashHandler::Destroy() -> void
{
    SetUnhandledExceptionFilter(nullptr);
    signal(SIGABRT, SIG_DFL);
}

auto WINAPI CrashHandler::OnException(EXCEPTION_POINTERS* info) -> LONG
{
    char error_message[512] = {};
    snprintf(error_message, 512, "%s has crashed.\n\nException 0x%08lX at address %p\r\n", APP_NAME, static_cast<unsigned long>(info->ExceptionRecord->ExceptionCode), info->ExceptionRecord->ExceptionAddress);
    MessageBoxA(NULL, error_message, APP_NAME, MB_OK);

    return EXCEPTION_EXECUTE_HANDLER;
}

auto CrashHandler::OnAbort([[maybe_unused]] int signal_number) -> void
{
    char error_message[512] = {};
    snprintf(error_message, 512, "%s was terminated by an unhandled error.\r\n", APP_NAME);
    MessageBoxA(NULL, error_message, APP_NAME, MB_OK);

    _exit(EXIT_FAILURE);
}
