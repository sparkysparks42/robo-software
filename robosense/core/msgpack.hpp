// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// The msgpack subset the command socket uses: nil, bool, int, float, str, array, map with string
// keys. Enough to interoperate with Python's `msgpack` package (use_bin_type, raw=False).
#pragma once

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace robosense::msgpack {

struct Value;
struct Entry;
using Array = std::vector<Value>;
using Map = std::vector<Entry>;

struct Value {
  std::variant<std::monostate, bool, int64_t, double, std::string, Array, Map> v;

  // Defined below, after Entry is complete: clang will not build the variant's members while
  // Map's element type is still incomplete.
  Value();
  Value(std::nullptr_t);
  Value(bool b);
  Value(int i);
  Value(int64_t i);
  Value(uint64_t i);
  Value(double d);
  Value(const char* s);
  Value(std::string s);
  Value(Array a);
  Value(Map m);

  [[nodiscard]] bool is_nil() const { return std::holds_alternative<std::monostate>(v); }
  [[nodiscard]] const Value* get(std::string_view key) const;
  [[nodiscard]] std::optional<std::string> as_string() const;
  [[nodiscard]] std::optional<double> as_number() const;
  [[nodiscard]] std::optional<int64_t> as_int() const;
  [[nodiscard]] std::optional<bool> as_bool() const;
};

struct Entry {
  std::string key;
  Value value;
};

inline Value::Value() = default;
inline Value::Value(std::nullptr_t) {}
inline Value::Value(bool b) : v(b) {}
inline Value::Value(int i) : v(static_cast<int64_t>(i)) {}
inline Value::Value(int64_t i) : v(i) {}
inline Value::Value(uint64_t i) : v(static_cast<int64_t>(i)) {}
inline Value::Value(double d) : v(d) {}
inline Value::Value(const char* s) : v(std::string(s)) {}
inline Value::Value(std::string s) : v(std::move(s)) {}
inline Value::Value(Array a) : v(std::move(a)) {}
inline Value::Value(Map m) : v(std::move(m)) {}

class DecodeError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

void encode(const Value& value, std::string& out);
std::string encode(const Value& value);
// Throws DecodeError on malformed or unsupported input, or trailing bytes.
Value decode(std::string_view bytes);

}  // namespace robosense::msgpack
