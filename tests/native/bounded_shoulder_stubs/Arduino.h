#pragma once
#include "../stubs/Arduino.h"
#include <cstdio>
#include <string>
void delayMicroseconds(uint32_t us);

// Arduino formatting only; the shoulder, bounded service and driver are real.
class String {
public:
  std::string value;
  String() = default;
  String(const char* s) : value(s) {}
  template<class Number> String(Number v) : value(std::to_string(v)) {}
  String(float v, int precision) {
    char buffer[80];
    std::snprintf(buffer, sizeof(buffer), "%.*f", precision, v);
    value = buffer;
  }
  String& operator+=(const char* s) { value += s; return *this; }
  String& operator+=(char* s) { value += s; return *this; }
  String& operator+=(const String& s) { value += s.value; return *this; }
  String& operator+=(char s) { value += s; return *this; }
  template<class Number> String& operator+=(Number v) { value += std::to_string(v); return *this; }
  const char* c_str() const { return value.c_str(); }
};
inline String operator+(String a, const String& b) { a += b; return a; }
