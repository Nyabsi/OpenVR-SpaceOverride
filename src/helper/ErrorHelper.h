// SPDX-License-Identifier: AGPL-3.0-only

#pragma once

#include <cstdio>
#include <format>
#include <fstream>
#include <string>

#include <SDL3/SDL.h>

#include <config.hpp>

namespace ErrorHelper {
    inline auto Show(const std::string& message) -> void
    {
        printf("%s\n\n", message.c_str());

        if (SDL_ShowSimpleMessageBox(SDL_MESSAGEBOX_ERROR, APP_NAME, message.c_str(), nullptr))
            return;

#ifdef __linux
        char* directory = SDL_GetPrefPath("Nyabsi", APP_NAME);
        if (directory == nullptr)
            return;

        std::string error_path = {};
        error_path += directory;
        error_path += "error.txt";
        SDL_free(directory);

        std::ofstream file(error_path);
        file << message << "\n";
        file.close();

        const char* arguments[] = { "xdg-open", error_path.c_str(), nullptr };
        SDL_Process* process = SDL_CreateProcess(arguments, false);
        if (process != nullptr) {
            SDL_WaitProcess(process, true, nullptr);
            SDL_DestroyProcess(process);
        }
#endif
    }
}
