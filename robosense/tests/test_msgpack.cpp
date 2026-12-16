// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include <gtest/gtest.h>

#include <string>

#include "core/msgpack.hpp"

namespace robosense::msgpack {
namespace {

std::string hex(const std::string& b) {
  static const char* d = "0123456789abcdef";
  std::string out;
  for (unsigned char c : b) {
    out += d[c >> 4];
    out += d[c & 15];
  }
  return out;
}

// Reference bytes from Python: msgpack.packb({...}, use_bin_type=True).hex()
TEST(Msgpack, MatchesPythonEncoding) {
  EXPECT_EQ(hex(encode(Map{{"cmd", "ping"}, {"id", 1}})), "82a3636d64a470696e67a2696401");
  EXPECT_EQ(hex(encode(Value(1.5))), "cb3ff8000000000000");
  EXPECT_EQ(hex(encode(Value(-1))), "ff");
  EXPECT_EQ(hex(encode(Value(-200))), "d1ff38");
  EXPECT_EQ(hex(encode(Value(300))), "cd012c");
  EXPECT_EQ(hex(encode(Value(nullptr))), "c0");
  EXPECT_EQ(hex(encode(Array{true, false})), "92c3c2");
}

TEST(Msgpack, RoundTrip) {
  const Value v = Map{{"a", Array{1, -5, 70000, -70000, int64_t{1} << 40, 2.25, "x", nullptr}},
                      {"b", Map{{"nested", true}}},
                      {"s", std::string(300, 'z')}};
  const Value back = decode(encode(v));
  const auto* a = std::get_if<Array>(&back.get("a")->v);
  ASSERT_NE(a, nullptr);
  ASSERT_EQ(a->size(), 8U);
  EXPECT_EQ((*a)[2].as_int(), 70000);
  EXPECT_EQ((*a)[3].as_int(), -70000);
  EXPECT_EQ((*a)[4].as_int(), int64_t{1} << 40);
  EXPECT_EQ((*a)[5].as_number(), 2.25);
  EXPECT_TRUE((*a)[7].is_nil());
  EXPECT_EQ(back.get("b")->get("nested")->as_bool(), true);
  EXPECT_EQ(back.get("s")->as_string()->size(), 300U);
}

TEST(Msgpack, DecodesPythonFloat32AndBigInts) {
  EXPECT_EQ(decode(std::string("\xca\x3f\xc0\x00\x00", 5)).as_number(), 1.5);
  EXPECT_EQ(decode(std::string("\xcf\x00\x00\x00\x01\x00\x00\x00\x00", 9)).as_int(), int64_t{1} << 32);
}

TEST(Msgpack, RejectsMalformedInput) {
  EXPECT_THROW(decode(std::string("\x82\xa3" "cmd", 5)), DecodeError);           // truncated
  EXPECT_THROW(decode(std::string("\x81\x01\x02", 3)), DecodeError);              // non-string key
  EXPECT_THROW(decode(std::string("\xc4\x01\x00", 3)), DecodeError);              // bin unsupported
  EXPECT_THROW(decode(std::string("\x01\x02", 2)), DecodeError);                  // trailing bytes
  EXPECT_THROW(decode(std::string("\xdd\xff\xff\xff\xff", 5)), DecodeError);      // huge array
  EXPECT_THROW(decode(std::string(40, '\x91') + std::string("\x01")), DecodeError);  // too deep
}

}  // namespace
}  // namespace robosense::msgpack
