#pragma once
#include "lab/peer_bundle.hpp"

#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <map>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

namespace lab {

// v5 canonical encoding. Named fields in schema order, length-prefixed
// UTF-8 and sequences, little-endian 64-bit scalars, IEEE doubles.
// Do not serialize object padding, pointers, callbacks or wall clock times.
class ScientificDigest {
    std::string bytes_;

    void word(std::uint64_t u) {
        for (int i = 0; i < 8; ++i) {
            bytes_.push_back(static_cast<char>(u & 255));
            u >>= 8;
        }
    }
    void encode(std::string_view s) {
        bytes_ += 's';
        word(s.size());
        bytes_.append(s);
    }
    void encode(double x) {
        bytes_ += 'd';
        word(std::isnan(x) ? UINT64_C(0x7ff8000000000000) :
             std::bit_cast<std::uint64_t>(x == 0.0 ? 0.0 : x));
    }
    template<class T> requires (std::is_integral_v<T> || std::is_enum_v<T>)
    void encode(T i) {
        bytes_ += std::is_same_v<T, bool> ? 'b' : 'i';
        word(static_cast<std::uint64_t>(i));
    }
    template<class T> requires requires(ScientificDigest &d, const T &x) { append_science(d, x); }
    void encode(const T &x) {
        bytes_ += '{';
        append_science(*this, x);
        bytes_ += '}';
    }
    template<class T, std::size_t N>
    void encode(const std::array<T, N> &arr) {
        bytes_ += 'a';
        word(N);
        for (const auto &x : arr) encode(x);
    }
    template<class A, class B>
    void encode(const std::pair<A, B> &p) {
        bytes_ += 'p';
        encode(p.first);
        encode(p.second);
    }
    template<class T>
    void encode(const std::vector<T> &v) {
        bytes_ += 'v';
        word(v.size());
        for (const T &x : v) encode(x);
    }
    template<class K, class T>
    void encode(const std::map<K, T> &m) {
        bytes_ += 'm';
        word(m.size());
        for (const auto &[k, x] : m) {
            encode(k);
            encode(x);
        }
    }
public:
    explicit ScientificDigest(std::string_view schema) : bytes_("aerolab.science.v5") { encode(schema); }
    template<class T>
    void field(std::string_view key, const T &value) {
        encode(key);
        encode(value);
    }
    std::string finish() const { return lab::sha256_hex_str(bytes_); }
};
} // namespace lab
