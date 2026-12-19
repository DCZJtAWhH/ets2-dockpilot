#pragma once
#include <windows.h>
#include <iostream>
#include <stdexcept>
#define CHECK(expr) do { if (!(expr)) throw std::runtime_error(#expr); } while (false)

template<class Predicate>
void eventually(Predicate ready) {
    auto deadline = GetTickCount64() + 5000;
    while (!ready()) {
        if (GetTickCount64() > deadline) throw std::runtime_error("timeout");
        Sleep(20);
    }
}
