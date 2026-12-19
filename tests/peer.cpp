#include "link.hpp"
#include "check.hpp"

using namespace dp;
int main(int argc, char** argv) {
    CHECK(argc == 2);
    auto run = std::stoull(argv[1]);
    Handle pipe(CreateFileW(pipeName(run).c_str(), GENERIC_READ | GENERIC_WRITE, 0,
                            nullptr, OPEN_EXISTING, FILE_FLAG_OVERLAPPED, nullptr));
    Link link(pipe.value);
    Message message;
    CHECK(link.receive(message));
    message.kind = Kind::ready;
    message.instance = processStart();
    char fault[32]{};
    GetEnvironmentVariableA("PEER_FAULT", fault, sizeof(fault));
    if (std::string_view(fault) == "version") ++message.version;
    CHECK(link.send(message));
    if (message.version != Message{}.version) { Sleep(4000); return 0; }
    CHECK(link.receive(message) && message.kind == Kind::ping);
    if (std::string_view(fault) == "timeout") { Sleep(4000); return 0; }
    CloseHandle(pipe.value);
    pipe.value = nullptr;
    Sleep(4000);
}
