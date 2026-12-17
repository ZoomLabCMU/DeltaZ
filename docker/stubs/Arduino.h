// Minimal host-side stand-in for the Arduino core, just enough to compile
// Arduino/DeltaZ_communication/DeltaRobot.cpp with g++ (no hardware access).
#pragma once
#include <cmath>
#include <cstdio>
#include <string>

using std::sqrt;
using std::sin;
using std::cos;
using std::atan;

inline long round(float v) { return std::lround(v); }

class String : public std::string {
 public:
  String() = default;
  String(const char *s) : std::string(s) {}
  String(const std::string &s) : std::string(s) {}
  String(long v) : std::string(std::to_string(v)) {}
  String(int v) : std::string(std::to_string(v)) {}
};
inline String operator+(const String &a, const String &b) {
  return String(static_cast<const std::string &>(a) + static_cast<const std::string &>(b));
}
inline String operator+(const String &a, long v) { return a + String(v); }

class HostSerial {
 public:
  void print(const char *s) { std::fputs(s, stdout); }
  void print(float v, int digits) { std::printf("%.*f", digits, static_cast<double>(v)); }
  void println(const char *s) { std::puts(s); }
  void println(const String &s) { std::puts(s.c_str()); }
  void println(float v, int digits) { std::printf("%.*f\n", digits, static_cast<double>(v)); }
};
extern HostSerial Serial;
