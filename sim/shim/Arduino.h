// Host shim for Arduino.h - just enough for lib/bms-core + BmsLvglUi on Linux.
// NOT the real Arduino core; the sim never touches hardware.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <string>
#include <stdarg.h>

typedef bool boolean;
typedef uint8_t byte;

extern uint32_t g_sim_millis;             // set by the sim driver (main.cpp)
static inline uint32_t millis() { return g_sim_millis; }
static inline void delay(uint32_t) {}

// Minimal String: only what lib/bms-core and the UI use
// (default/const char* ctor, =, +=, reserve, length, c_str).
class String {
public:
    String() {}
    String(const char *s) : s_(s ? s : "") {}
    String(const String &o) : s_(o.s_) {}
    String &operator=(const char *s) { s_ = s ? s : ""; return *this; }
    String &operator=(const String &o) { s_ = o.s_; return *this; }
    String &operator+=(const char *s) { if (s) s_ += s; return *this; }
    String &operator+=(const String &o) { s_ += o.s_; return *this; }
    void reserve(size_t n) { s_.reserve(n); }
    size_t length() const { return s_.size(); }
    const char *c_str() const { return s_.c_str(); }
private:
    std::string s_;
};

// Minimal Serial sink. The sim does not print to a console; these just compile
// the lib/bms-core debug paths (printPackDetails, Logger) that are never called.
struct HostSerial {
    void begin(unsigned long = 0) {}
    void print(const char *s) { if (s) fputs(s, stdout); }
    void print(unsigned long v) { printf("%lu", v); }
    void print(int v) { printf("%d", v); }
    void print(float v) { printf("%f", (double)v); }
    void println(const char *s = "") { if (s) fputs(s, stdout); fputc('\n', stdout); }
    int printf(const char *fmt, ...) {
        va_list ap; va_start(ap, fmt); int n = vprintf(fmt, ap); va_end(ap); return n;
    }
};
static HostSerial Serial;
