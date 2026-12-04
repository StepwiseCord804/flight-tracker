#pragma once
#include <Arduino.h>
#include <Client.h>

// Wraps the raw connection of an HTTP/1.1 response and yields only the body,
// decoding "Transfer-Encoding: chunked" if the server uses it. (Some servers,
// e.g. adsb.lol, refuse HTTP/1.0 with "426 Upgrade Required", so we can't
// avoid chunking by downgrading.)
//
// Reads the connection in blocks (when given the Client): going through TLS
// one byte at a time made a 300 KB answer take ~9 s.
//
// Never busy-waits: the JSON parser reads through readBytes(), and Arduino's
// own version spins without pausing while it waits for data. A network stall
// of 5 s in the middle of an aircraft then starved the idle task, and the task
// watchdog restarted the board. Ours sleeps 1 ms between tries.
class BodyStream : public Stream {
 public:
  BodyStream(Stream& raw, bool chunked, uint32_t timeoutMs = 8000, Client* bulk = nullptr)
      : raw_(raw), bulk_(bulk), chunked_(chunked), timeoutMs_(timeoutMs) {
    setTimeout(timeoutMs);
  }

  int available() override {
    if (!chunked_) return rawAvailable();
    if (!ensureChunk()) return 0;
    int a = rawAvailable();
    return a < (int)remaining_ ? a : (int)remaining_;
  }

  int read() override {
    if (!chunked_) return rawRead();
    if (!ensureChunk()) return -1;
    int c = rawRead();
    if (c >= 0) remaining_--;
    return c;
  }

  int peek() override {
    if (!chunked_) return rawPeek();
    if (!ensureChunk()) return -1;
    return rawPeek();
  }

  size_t write(uint8_t) override { return 0; }

  using Stream::readBytes;
  size_t readBytes(char* buf, size_t len) override {
    size_t n = 0;
    uint32_t t0 = millis();
    while (n < len) {
      int c = read();
      if (c >= 0) {
        buf[n++] = (char)c;
        continue;
      }
      if (done_ || (bulk_ && !bulk_->connected() && raw_.available() <= 0)) break;  // body ended
      if (millis() - t0 >= timeoutMs_) break;
      delay(1);
    }
    return n;
  }

 private:
  // ---- buffered access to the connection
  bool fill() {
    bufPos_ = bufLen_ = 0;
    // Even with data pouring in, let the idle task run now and then.
    if (millis() - lastPause_ >= 50) {
      delay(1);
      lastPause_ = millis();
    }
    if (bulk_) {
      int a = raw_.available();
      if (a <= 0) return false;
      int n = bulk_->read(buf_, a < (int)sizeof(buf_) ? a : (int)sizeof(buf_));
      if (n > 0) bufLen_ = n;
    } else {
      int c = raw_.read();
      if (c >= 0) { buf_[0] = (uint8_t)c; bufLen_ = 1; }
    }
    return bufLen_ > 0;
  }
  int rawRead() {
    if (bufPos_ >= bufLen_ && !fill()) return -1;
    return buf_[bufPos_++];
  }
  int rawPeek() {
    if (bufPos_ >= bufLen_ && !fill()) return -1;
    return buf_[bufPos_];
  }
  int rawAvailable() { return (int)(bufLen_ - bufPos_) + raw_.available(); }

  int rawReadWait() {
    uint32_t t0 = millis();
    while (millis() - t0 < timeoutMs_) {
      int c = rawRead();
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
  Client* bulk_;
  bool chunked_;
  uint32_t timeoutMs_;
  uint32_t remaining_ = 0;
  bool first_ = true;
  bool done_ = false;
  uint8_t buf_[512];
  size_t bufPos_ = 0, bufLen_ = 0;
  uint32_t lastPause_ = 0;
};
