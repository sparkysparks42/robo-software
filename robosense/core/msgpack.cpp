// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include "core/msgpack.hpp"

#include <bit>
#include <cstring>

namespace robosense::msgpack {
namespace {

constexpr int kMaxDepth = 32;

template <class U>
void put_be(std::string& out, U v) {
  for (int shift = static_cast<int>(sizeof(U) * 8) - 8; shift >= 0; shift -= 8) {
    out.push_back(static_cast<char>((v >> shift) & 0xFF));
  }
}

void put_len(std::string& out, size_t n, uint8_t fix_base, size_t fix_max, uint8_t tag8,
             uint8_t tag16, uint8_t tag32) {
  if (n <= fix_max) {
    out.push_back(static_cast<char>(fix_base | n));
  } else if (tag8 != 0 && n <= 0xFF) {
    out.push_back(static_cast<char>(tag8));
    out.push_back(static_cast<char>(n));
  } else if (n <= 0xFFFF) {
    out.push_back(static_cast<char>(tag16));
    put_be<uint16_t>(out, static_cast<uint16_t>(n));
  } else {
    out.push_back(static_cast<char>(tag32));
    put_be<uint32_t>(out, static_cast<uint32_t>(n));
  }
}

void put_str(std::string& out, std::string_view s) {
  put_len(out, s.size(), 0xA0, 31, 0xD9, 0xDA, 0xDB);
  out.append(s);
}

void put_int(std::string& out, int64_t i) {
  if (i >= 0) {
    if (i <= 0x7F) {
      out.push_back(static_cast<char>(i));
    } else if (i <= 0xFF) {
      out.push_back(static_cast<char>(0xCC));
      out.push_back(static_cast<char>(i));
    } else if (i <= 0xFFFF) {
      out.push_back(static_cast<char>(0xCD));
      put_be<uint16_t>(out, static_cast<uint16_t>(i));
    } else if (i <= 0xFFFFFFFFLL) {
      out.push_back(static_cast<char>(0xCE));
      put_be<uint32_t>(out, static_cast<uint32_t>(i));
    } else {
      out.push_back(static_cast<char>(0xCF));
      put_be<uint64_t>(out, static_cast<uint64_t>(i));
    }
  } else if (i >= -32) {
    out.push_back(static_cast<char>(i));
  } else if (i >= INT8_MIN) {
    out.push_back(static_cast<char>(0xD0));
    out.push_back(static_cast<char>(i));
  } else if (i >= INT16_MIN) {
    out.push_back(static_cast<char>(0xD1));
    put_be<uint16_t>(out, static_cast<uint16_t>(i));
  } else if (i >= INT32_MIN) {
    out.push_back(static_cast<char>(0xD2));
    put_be<uint32_t>(out, static_cast<uint32_t>(i));
  } else {
    out.push_back(static_cast<char>(0xD3));
    put_be<uint64_t>(out, static_cast<uint64_t>(i));
  }
}

class Reader {
 public:
  explicit Reader(std::string_view b) : b_(b) {}

  Value value(int depth) {
    if (depth > kMaxDepth) {
      throw DecodeError("msgpack nesting too deep");
    }
    const uint8_t t = byte();
    if (t <= 0x7F) {
      return Value(static_cast<int64_t>(t));
    }
    if (t >= 0xE0) {
      return Value(static_cast<int64_t>(static_cast<int8_t>(t)));
    }
    if ((t & 0xE0) == 0xA0) {
      return Value(str(t & 0x1F));
    }
    if ((t & 0xF0) == 0x90) {
      return array(t & 0x0F, depth);
    }
    if ((t & 0xF0) == 0x80) {
      return map(t & 0x0F, depth);
    }
    switch (t) {
      case 0xC0: return Value(nullptr);
      case 0xC2: return Value(false);
      case 0xC3: return Value(true);
      case 0xCA: return Value(static_cast<double>(std::bit_cast<float>(be<uint32_t>())));
      case 0xCB: return Value(std::bit_cast<double>(be<uint64_t>()));
      case 0xCC: return Value(static_cast<int64_t>(be<uint8_t>()));
      case 0xCD: return Value(static_cast<int64_t>(be<uint16_t>()));
      case 0xCE: return Value(static_cast<int64_t>(be<uint32_t>()));
      case 0xCF: {
        const uint64_t u = be<uint64_t>();
        if (u > static_cast<uint64_t>(INT64_MAX)) {
          throw DecodeError("msgpack uint64 out of range");
        }
        return Value(static_cast<int64_t>(u));
      }
      case 0xD0: return Value(static_cast<int64_t>(static_cast<int8_t>(be<uint8_t>())));
      case 0xD1: return Value(static_cast<int64_t>(static_cast<int16_t>(be<uint16_t>())));
      case 0xD2: return Value(static_cast<int64_t>(static_cast<int32_t>(be<uint32_t>())));
      case 0xD3: return Value(static_cast<int64_t>(be<uint64_t>()));
      case 0xD9: return Value(str(be<uint8_t>()));
      case 0xDA: return Value(str(be<uint16_t>()));
      case 0xDB: return Value(str(be<uint32_t>()));
      case 0xDC: return array(be<uint16_t>(), depth);
      case 0xDD: return array(be<uint32_t>(), depth);
      case 0xDE: return map(be<uint16_t>(), depth);
      case 0xDF: return map(be<uint32_t>(), depth);
      default: throw DecodeError("unsupported msgpack type byte");
    }
  }

  [[nodiscard]] bool done() const { return pos_ == b_.size(); }

 private:
  uint8_t byte() {
    need(1);
    return static_cast<uint8_t>(b_[pos_++]);
  }

  void need(size_t n) const {
    if (b_.size() - pos_ < n) {
      throw DecodeError("msgpack truncated");
    }
  }

  template <class U>
  U be() {
    need(sizeof(U));
    U v = 0;
    for (size_t i = 0; i < sizeof(U); ++i) {
      v = static_cast<U>((v << 8) | static_cast<uint8_t>(b_[pos_++]));
    }
    return v;
  }

  std::string str(size_t n) {
    need(n);
    std::string s(b_.substr(pos_, n));
    pos_ += n;
    return s;
  }

  Value array(size_t n, int depth) {
    need(n);  // every element is at least one byte
    Array a;
    a.reserve(n);
    for (size_t i = 0; i < n; ++i) {
      a.push_back(value(depth + 1));
    }
    return Value(std::move(a));
  }

  Value map(size_t n, int depth) {
    need(2 * n);
    Map m;
    m.reserve(n);
    for (size_t i = 0; i < n; ++i) {
      Value k = value(depth + 1);
      auto ks = k.as_string();
      if (!ks) {
        throw DecodeError("msgpack map key is not a string");
      }
      m.push_back(Entry{std::move(*ks), value(depth + 1)});
    }
    return Value(std::move(m));
  }

  std::string_view b_;
  size_t pos_ = 0;
};

}  // namespace

const Value* Value::get(std::string_view key) const {
  if (const auto* m = std::get_if<Map>(&v)) {
    for (const auto& e : *m) {
      if (e.key == key) {
        return &e.value;
      }
    }
  }
  return nullptr;
}

std::optional<std::string> Value::as_string() const {
  if (const auto* s = std::get_if<std::string>(&v)) {
    return *s;
  }
  return std::nullopt;
}

std::optional<double> Value::as_number() const {
  if (const auto* d = std::get_if<double>(&v)) {
    return *d;
  }
  if (const auto* i = std::get_if<int64_t>(&v)) {
    return static_cast<double>(*i);
  }
  return std::nullopt;
}

std::optional<int64_t> Value::as_int() const {
  if (const auto* i = std::get_if<int64_t>(&v)) {
    return *i;
  }
  return std::nullopt;
}

std::optional<bool> Value::as_bool() const {
  if (const auto* b = std::get_if<bool>(&v)) {
    return *b;
  }
  return std::nullopt;
}

void encode(const Value& value, std::string& out) {
  struct Visitor {
    std::string& out;
    void operator()(std::monostate) const { out.push_back(static_cast<char>(0xC0)); }
    void operator()(bool b) const { out.push_back(static_cast<char>(b ? 0xC3 : 0xC2)); }
    void operator()(int64_t i) const { put_int(out, i); }
    void operator()(double d) const {
      out.push_back(static_cast<char>(0xCB));
      put_be<uint64_t>(out, std::bit_cast<uint64_t>(d));
    }
    void operator()(const std::string& s) const { put_str(out, s); }
    void operator()(const Array& a) const {
      put_len(out, a.size(), 0x90, 15, 0, 0xDC, 0xDD);
      for (const auto& e : a) {
        encode(e, out);
      }
    }
    void operator()(const Map& m) const {
      put_len(out, m.size(), 0x80, 15, 0, 0xDE, 0xDF);
      for (const auto& e : m) {
        put_str(out, e.key);
        encode(e.value, out);
      }
    }
  };
  std::visit(Visitor{out}, value.v);
}

std::string encode(const Value& value) {
  std::string out;
  encode(value, out);
  return out;
}

Value decode(std::string_view bytes) {
  Reader r(bytes);
  Value v = r.value(0);
  if (!r.done()) {
    throw DecodeError("trailing bytes after msgpack value");
  }
  return v;
}

}  // namespace robosense::msgpack
