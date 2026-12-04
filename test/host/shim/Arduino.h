// Minimal Arduino shim so parse.cpp can be unit-tested on a PC.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>
#include <math.h>
#include <chrono>
#include <thread>

inline uint32_t millis() {
  using namespace std::chrono;
  static auto t0 = steady_clock::now();
  return (uint32_t)duration_cast<milliseconds>(steady_clock::now() - t0).count();
}
inline void delay(uint32_t ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

#if !defined(__GLIBC__) || (__GLIBC__ == 2 && __GLIBC_MINOR__ < 38)
inline size_t strlcpy(char* d, const char* s, size_t n) {
  size_t l = strlen(s);
  if (n) { size_t c = l >= n ? n - 1 : l; memcpy(d, s, c); d[c] = 0; }
  return l;
}
#endif

class Print {
 public:
  virtual ~Print() {}
  virtual size_t write(uint8_t c) = 0;
  virtual size_t write(const uint8_t* b, size_t n) {
    size_t i = 0;
    while (i < n && write(b[i])) i++;
    return i;
  }
};

class Printable {
 public:
  virtual ~Printable() {}
  virtual size_t printTo(Print& p) const = 0;
};

class Stream : public Print {
 public:
  size_t write(uint8_t) override { return 0; }
  virtual ~Stream() {}
  virtual int available() = 0;
  virtual int read() = 0;
  virtual int peek() = 0;
  void setTimeout(uint32_t ms) { timeout_ = ms; }
  virtual size_t readBytes(char* buf, size_t len) {  // virtual on the ESP32 too
    size_t n = 0;
    uint32_t t0 = millis();
    while (n < len && millis() - t0 < timeout_) {
      int c = read();
      if (c < 0) { delay(1); continue; }
      buf[n++] = (char)c;
    }
    return n;
  }
 protected:
  uint32_t timeout_ = 1000;
};

class Client : public Stream {
 public:
  virtual int read(uint8_t* buf, size_t size) = 0;
  virtual uint8_t connected() { return 1; }
  using Stream::read;
};
