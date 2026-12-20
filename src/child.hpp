#pragma once
#include "link.hpp"
#include <filesystem>
#include <vector>

namespace dp {
// Assign at creation, so even a host crash during startup cannot orphan a core.
class Child {
    Handle job{CreateJobObjectW(nullptr, nullptr)};
public:
    Handle process{nullptr};
    DWORD pid{};
    DWORD exitWaitMs = 300;

    bool launch(HMODULE module, Id run) {
        JOBOBJECT_EXTENDED_LIMIT_INFORMATION limits{};
        limits.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
        if (!job || !SetInformationJobObject(job.value, JobObjectExtendedLimitInformation,
                                             &limits, sizeof(limits))) return false;

        std::wstring path(32768, L'\0');
        auto length = GetModuleFileNameW(module, path.data(), static_cast<DWORD>(path.size()));
        if (!length || length == path.size()) return false;
        path.resize(length);
        auto exe = std::filesystem::path(path).replace_filename(L"dockpilot-core.exe");
        auto command = L"\"" + exe.wstring() + L"\" " + std::to_wstring(run);

        STARTUPINFOEXW startup{};
        startup.StartupInfo.cb = sizeof(startup);
        SIZE_T size{};
        InitializeProcThreadAttributeList(nullptr, 1, 0, &size);
        std::vector<char> storage(size);
        auto attrs = reinterpret_cast<LPPROC_THREAD_ATTRIBUTE_LIST>(storage.data());
        if (!attrs || !InitializeProcThreadAttributeList(attrs, 1, 0, &size)) return false;
        startup.lpAttributeList = attrs;
        PROCESS_INFORMATION info{};
        bool ok = UpdateProcThreadAttribute(attrs, 0, PROC_THREAD_ATTRIBUTE_JOB_LIST,
                                          &job.value, sizeof(HANDLE), nullptr, nullptr) &&
                  CreateProcessW(exe.c_str(), command.data(), nullptr, nullptr, FALSE,
                                 EXTENDED_STARTUPINFO_PRESENT, nullptr, nullptr,
                                 &startup.StartupInfo, &info);
        DeleteProcThreadAttributeList(attrs);
        if (!ok) return false;
        CloseHandle(info.hThread);
        process.value = info.hProcess;
        pid = info.dwProcessId;
        return true;
    }

    ~Child() {
        if (process && WaitForSingleObject(process.value, exitWaitMs) == WAIT_TIMEOUT) {
            TerminateJobObject(job.value, 1);
            WaitForSingleObject(process.value, INFINITE);
        }
    }
};
}
