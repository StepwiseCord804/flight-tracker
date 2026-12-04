#pragma once
#include <Arduino.h>

// Wraps the raw connection of an HTTP/1.1 response and yields only the body,
// decoding "Transfer-Encoding: chunked" if the server uses it. (Some servers,
// e.g. adsb.lol, refuse HTTP/1.0 with "426 Upgrade Required", so we can't
// avoid chunking by downgrading.)
class BodyStream : public Stream {
 public:
  BodyStream(Stream& raw, bool chunked, uint32_t timeoutMs = 8000)
      : raw_(raw), chunked_(chunked), timeoutMs_(timeoutMs) {
    setTimeout(timeoutMs);
  }

  int available() override {
    if (!chunked_) return raw_.available();
    if (!ensureChunk()) return 0;
    int a = raw_.available();
    return a < (int)remaining_ ? a : (int)remaining_;
  }

  int read() override {
    if (!chunked_) return raw_.read();
    if (!ensureChunk()) return -1;
    int c = raw_.read();
    if (c >= 0) remaining_--;
    return c;
  }

  int peek() override {
    if (!chunked_) return raw_.peek();
    if (!ensureChunk()) return -1;
    return raw_.peek();
  }

  size_t write(uint8_t) override { return 0; }

 private:
  int rawReadWait() {
    uint32_t t0 = millis();
    while (millis() - t0 < timeoutMs_) {
      int c = raw_.read();
      if (c >= 0) return c;
      delay(1);
    }
    return -1;
  }

  // Reads one CRLF-terminated line (CR dropped). Returns false on timeout.
  bool readLine(char* buf, size_t len) {
    size_t n = 0;
    for (;;) {
      int c = rawReadWait();
      if (c < 0) return false;
      if (c == '\n') break;
      if (c != '\r' && buf && n + 1 < len) buf[n++] = (char)c;
    }
    if (buf && len) buf[n] = 0;
    return true;
  }

  // Positions us inside a chunk that still has data. Returns false at the end
  // of the body or on error.
  bool ensureChunk() {
    if (done_) return false;
    if (remaining_ > 0) return true;
    if (!first_ && !readLine(nullptr, 0)) { done_ = true; return false; }  // CRLF after data
    first_ = false;
    char line[24];
    do {
      if (!readLine(line, sizeof(line))) { done_ = true; return false; }
    } while (line[0] == 0);  // tolerate stray blank lines
    remaining_ = strtoul(line, nullptr, 16);  // ignores ";extensions"
    if (remaining_ == 0) { done_ = true; return false; }
    return true;
  }

  Stream& raw_;
  bool chunked_;
  uint32_t timeoutMs_;
  uint32_t remaining_ = 0;
  bool first_ = true;
  bool done_ = false;
};
