#include "lab/engineering_document.hpp"
#include "lab/peer_bundle.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <random>
#include <set>
#include <sstream>
#include <thread>
#include <unordered_set>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <bcrypt.h>
#ifdef _MSC_VER
#pragma comment(lib, "bcrypt.lib")
#endif
#else
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

namespace lab {
namespace json {

const Value *Value::find(const std::string &key) const {
    const auto *obj = std::get_if<Object>(&data);
    if (!obj) return nullptr;
    for (const auto &kv : *obj) {
        if (kv.first == key) return &kv.second;
    }
    return nullptr;
}

Value *Value::find_mut(const std::string &key) {
    auto *obj = std::get_if<Object>(&data);
    if (!obj) return nullptr;
    for (auto &kv : *obj) {
        if (kv.first == key) return &kv.second;
    }
    return nullptr;
}

void Value::set(const std::string &key, Value val) {
    if (!std::holds_alternative<Object>(data)) {
        data = Object{};
    }
    auto &obj = std::get<Object>(data);
    for (auto &kv : obj) {
        if (kv.first == key) {
            kv.second = std::move(val);
            return;
        }
    }
    obj.emplace_back(key, std::move(val));
}

bool Value::get_bool(bool fallback) const {
    if (const auto *b = std::get_if<bool>(&data)) return *b;
    return fallback;
}

bool Value::try_double(double &out) const {
    const auto *n = std::get_if<NumberVal>(&data);
    if (!n) return false;
    const double v = n->is_int ? static_cast<double>(n->as_int) : n->as_double;
    if (!std::isfinite(v)) return false;
    out = v;
    return true;
}

bool Value::try_float(float &out) const {
    double d = 0.0;
    if (!try_double(d)) return false;
    const float f = static_cast<float>(d);
    if (!std::isfinite(f)) return false;
    out = f;
    return true;
}

bool Value::try_i64(std::int64_t &out) const {
    const auto *n = std::get_if<NumberVal>(&data);
    if (!n) return false;
    if (n->is_int) {
        out = n->as_int;
        return true;
    }
    if (!std::isfinite(n->as_double)) return false;
    if (n->as_double < static_cast<double>(INT64_MIN) || n->as_double > 9007199254740992.0) {
        return false;
    }
    const double tr = std::trunc(n->as_double);
    if (tr != n->as_double) return false;
    out = static_cast<std::int64_t>(tr);
    return true;
}

bool Value::try_int(int &out) const {
    std::int64_t v = 0;
    if (!try_i64(v)) return false;
    if (v < static_cast<std::int64_t>(INT32_MIN) || v > static_cast<std::int64_t>(INT32_MAX)) return false;
    out = static_cast<int>(v);
    return true;
}

std::string Value::get_string(const std::string &fallback) const {
    if (const auto *s = std::get_if<std::string>(&data)) return *s;
    return fallback;
}

namespace {

bool decode_next_utf8(const std::string &s, std::size_t &pos, std::uint32_t &cp_out) {
    if (pos >= s.size()) return false;
    const unsigned char b0 = static_cast<unsigned char>(s[pos]);
    if (b0 < 0x80u) {
        cp_out = b0;
        pos += 1;
        return true;
    }
    if ((b0 & 0xE0u) == 0xC0u) {
        if (pos + 1 >= s.size()) return false;
        const unsigned char b1 = static_cast<unsigned char>(s[pos + 1]);
        if ((b1 & 0xC0u) != 0x80u) return false;
        cp_out = ((b0 & 0x1Fu) << 6) | (b1 & 0x3Fu);
        if (cp_out < 0x80u) return false;
        pos += 2;
        return true;
    }
    if ((b0 & 0xF0u) == 0xE0u) {
        if (pos + 2 >= s.size()) return false;
        const unsigned char b1 = static_cast<unsigned char>(s[pos + 1]);
        const unsigned char b2 = static_cast<unsigned char>(s[pos + 2]);
        if ((b1 & 0xC0u) != 0x80u || (b2 & 0xC0u) != 0x80u) return false;
        cp_out = ((b0 & 0x0Fu) << 12) | ((b1 & 0x3Fu) << 6) | (b2 & 0x3Fu);
        if (cp_out < 0x800u || (cp_out >= 0xD800u && cp_out <= 0xDFFFu)) return false;
        pos += 3;
        return true;
    }
    if ((b0 & 0xF8u) == 0xF0u) {
        if (pos + 3 >= s.size()) return false;
        const unsigned char b1 = static_cast<unsigned char>(s[pos + 1]);
        const unsigned char b2 = static_cast<unsigned char>(s[pos + 2]);
        const unsigned char b3 = static_cast<unsigned char>(s[pos + 3]);
        if ((b1 & 0xC0u) != 0x80u || (b2 & 0xC0u) != 0x80u || (b3 & 0xC0u) != 0x80u) return false;
        cp_out = ((b0 & 0x07u) << 18) | ((b1 & 0x3Fu) << 12) | ((b2 & 0x3Fu) << 6) | (b3 & 0x3Fu);
        if (cp_out < 0x10000u || cp_out > 0x10FFFFu) return false;
        pos += 4;
        return true;
    }
    return false;
}

void append_utf8(std::string &out, std::uint32_t cp) {
    if (cp < 0x80u) {
        out.push_back(static_cast<char>(cp));
    } else if (cp < 0x800u) {
        out.push_back(static_cast<char>(0xC0u | (cp >> 6)));
        out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
    } else if (cp < 0x10000u) {
        out.push_back(static_cast<char>(0xE0u | (cp >> 12)));
        out.push_back(static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu)));
        out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
    } else {
        out.push_back(static_cast<char>(0xF0u | (cp >> 18)));
        out.push_back(static_cast<char>(0x80u | ((cp >> 12) & 0x3Fu)));
        out.push_back(static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu)));
        out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
    }
}

class StrictParser {
public:
    explicit StrictParser(const std::string &src) : src_(src) {}

    std::optional<Value> parse_root(std::string *err) {
        skip_ws();
        if (pos_ >= src_.size()) {
            return fail("Empty JSON input", err);
        }
        auto v = parse_value(0, err);
        if (!v.has_value()) return std::nullopt;
        skip_ws();
        if (pos_ != src_.size()) {
            return fail("Trailing non-whitespace tokens after JSON root", err);
        }
        return v;
    }

private:
    const std::string &src_;
    std::size_t pos_ = 0;
    static constexpr int kMaxDepth = 128;

    void skip_ws() {
        while (pos_ < src_.size()) {
            const char c = src_[pos_];
            if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
                ++pos_;
            } else {
                break;
            }
        }
    }

    std::optional<Value> fail(const std::string &msg, std::string *err) {
        if (err) {
            *err = msg + " (offset " + std::to_string(pos_) + ")";
        }
        return std::nullopt;
    }

    bool parse_hex4(std::uint16_t &out) {
        if (pos_ + 4 > src_.size()) return false;
        std::uint16_t v = 0;
        for (int i = 0; i < 4; ++i) {
            const char c = src_[pos_ + i];
            v <<= 4;
            if (c >= '0' && c <= '9') v |= static_cast<std::uint16_t>(c - '0');
            else if (c >= 'a' && c <= 'f') v |= static_cast<std::uint16_t>(10 + (c - 'a'));
            else if (c >= 'A' && c <= 'F') v |= static_cast<std::uint16_t>(10 + (c - 'A'));
            else return false;
        }
        pos_ += 4;
        out = v;
        return true;
    }

    bool parse_string_raw(std::string &out, std::string *err) {
        if (pos_ >= src_.size() || src_[pos_] != '"') {
            fail("Expected '\"'", err);
            return false;
        }
        ++pos_;
        out.clear();
        while (pos_ < src_.size()) {
            const unsigned char uc = static_cast<unsigned char>(src_[pos_]);
            if (uc == '"') {
                ++pos_;
                return true;
            }
            if (uc < 0x20u) {
                fail("Unescaped control character in JSON string", err);
                return false;
            }
            if (uc == '\\') {
                ++pos_;
                if (pos_ >= src_.size()) {
                    fail("Truncated escape sequence in JSON string", err);
                    return false;
                }
                const char esc = src_[pos_++];
                switch (esc) {
                case '"': out.push_back('"'); break;
                case '\\': out.push_back('\\'); break;
                case '/': out.push_back('/'); break;
                case 'b': out.push_back('\b'); break;
                case 'f': out.push_back('\f'); break;
                case 'n': out.push_back('\n'); break;
                case 'r': out.push_back('\r'); break;
                case 't': out.push_back('\t'); break;
                case 'u': {
                    std::uint16_t u1 = 0;
                    if (!parse_hex4(u1)) {
                        fail("Invalid \\uXXXX escape", err);
                        return false;
                    }
                    if (u1 >= 0xD800u && u1 <= 0xDBFFu) {
                        if (pos_ + 2 > src_.size() || src_[pos_] != '\\' || src_[pos_ + 1] != 'u') {
                            fail("Unpaired UTF-16 high surrogate", err);
                            return false;
                        }
                        pos_ += 2;
                        std::uint16_t u2 = 0;
                        if (!parse_hex4(u2) || u2 < 0xDC00u || u2 > 0xDFFFu) {
                            fail("Invalid UTF-16 low surrogate", err);
                            return false;
                        }
                        const std::uint32_t cp = 0x10000u + (((u1 - 0xD800u) << 10) | (u2 - 0xDC00u));
                        append_utf8(out, cp);
                    } else if (u1 >= 0xDC00u && u1 <= 0xDFFFu) {
                        fail("Unpaired UTF-16 low surrogate", err);
                        return false;
                    } else {
                        append_utf8(out, u1);
                    }
                    break;
                }
                default:
                    fail("Invalid escape sequence in JSON string", err);
                    return false;
                }
            } else if (uc < 0x80u) {
                out.push_back(static_cast<char>(uc));
                ++pos_;
            } else {
                std::uint32_t cp = 0;
                const std::size_t before = pos_;
                if (!decode_next_utf8(src_, pos_, cp)) {
                    fail("Invalid UTF-8 byte sequence in JSON string", err);
                    return false;
                }
                out.append(src_.data() + before, pos_ - before);
            }
        }
        fail("Unterminated JSON string", err);
        return false;
    }

    std::optional<Value> parse_number(std::string *err) {
        const std::size_t start = pos_;
        if (pos_ < src_.size() && src_[pos_] == '-') ++pos_;
        if (pos_ >= src_.size()) return fail("Incomplete number", err);
        if (src_[pos_] == '0') {
            ++pos_;
            if (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                return fail("Leading zeros forbidden in RFC 8259 numbers", err);
            }
        } else if (src_[pos_] >= '1' && src_[pos_] <= '9') {
            while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) ++pos_;
        } else {
            return fail("Malformed JSON number", err);
        }

        bool is_float = false;
        if (pos_ < src_.size() && src_[pos_] == '.') {
            is_float = true;
            ++pos_;
            if (pos_ >= src_.size() || !std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                return fail("Expected digit after decimal point", err);
            }
            while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) ++pos_;
        }
        if (pos_ < src_.size() && (src_[pos_] == 'e' || src_[pos_] == 'E')) {
            is_float = true;
            ++pos_;
            if (pos_ < src_.size() && (src_[pos_] == '+' || src_[pos_] == '-')) ++pos_;
            if (pos_ >= src_.size() || !std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                return fail("Expected exponent digits", err);
            }
            while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) ++pos_;
        }

        const char *begin = src_.data() + start;
        const char *end = src_.data() + pos_;
        if (!is_float) {
            std::int64_t iv = 0;
            const auto res = std::from_chars(begin, end, iv);
            if (res.ec == std::errc{} && res.ptr == end && !(start + 2 == pos_ && src_[start] == '-' && src_[start + 1] == '0')) {
                return Value(iv);
            }
        }
        double dv = 0.0;
        const auto fres = std::from_chars(begin, end, dv);
        if (fres.ec != std::errc{} || fres.ptr != end || !std::isfinite(dv)) {
            return fail("Number out of finite IEEE-754 double range", err);
        }
        return Value(dv);
    }

    std::optional<Value> parse_value(int depth, std::string *err) {
        if (depth > kMaxDepth) return fail("Maximum JSON nesting depth (128) exceeded", err);
        skip_ws();
        if (pos_ >= src_.size()) return fail("Unexpected end of JSON", err);
        const char c = src_[pos_];
        if (c == 'n') {
            if (src_.compare(pos_, 4, "null") == 0) {
                pos_ += 4;
                return Value(nullptr);
            }
            return fail("Invalid literal", err);
        }
        if (c == 't') {
            if (src_.compare(pos_, 4, "true") == 0) {
                pos_ += 4;
                return Value(true);
            }
            return fail("Invalid literal", err);
        }
        if (c == 'f') {
            if (src_.compare(pos_, 5, "false") == 0) {
                pos_ += 5;
                return Value(false);
            }
            return fail("Invalid literal", err);
        }
        if (c == '"') {
            std::string s;
            if (!parse_string_raw(s, err)) return std::nullopt;
            return Value(std::move(s));
        }
        if (c == '-' || (c >= '0' && c <= '9')) {
            return parse_number(err);
        }
        if (c == '[') {
            ++pos_;
            Array arr;
            skip_ws();
            if (pos_ < src_.size() && src_[pos_] == ']') {
                ++pos_;
                return Value(std::move(arr));
            }
            while (true) {
                auto elem = parse_value(depth + 1, err);
                if (!elem.has_value()) return std::nullopt;
                arr.push_back(std::move(*elem));
                skip_ws();
                if (pos_ >= src_.size()) return fail("Unterminated JSON array", err);
                if (src_[pos_] == ']') {
                    ++pos_;
                    return Value(std::move(arr));
                }
                if (src_[pos_] != ',') return fail("Expected ',' or ']' in JSON array", err);
                ++pos_;
            }
        }
        if (c == '{') {
            ++pos_;
            Object obj;
            std::unordered_set<std::string> seen_keys;
            skip_ws();
            if (pos_ < src_.size() && src_[pos_] == '}') {
                ++pos_;
                return Value(std::move(obj));
            }
            while (true) {
                skip_ws();
                std::string key;
                if (!parse_string_raw(key, err)) return std::nullopt;
                if (!seen_keys.insert(key).second) {
                    return fail("Duplicate JSON object key rejected: '" + key + "'", err);
                }
                skip_ws();
                if (pos_ >= src_.size() || src_[pos_] != ':') return fail("Expected ':' after object key", err);
                ++pos_;
                auto val = parse_value(depth + 1, err);
                if (!val.has_value()) return std::nullopt;
                obj.emplace_back(std::move(key), std::move(*val));
                skip_ws();
                if (pos_ >= src_.size()) return fail("Unterminated JSON object", err);
                if (src_[pos_] == '}') {
                    ++pos_;
                    return Value(std::move(obj));
                }
                if (src_[pos_] != ',') return fail("Expected ',' or '}' in JSON object", err);
                ++pos_;
            }
        }
        return fail("Unexpected token in JSON", err);
    }
};

void escape_jcs_string(std::string &out, const std::string &s) {
    out.push_back('"');
    for (unsigned char ch : s) {
        switch (ch) {
        case '"': out += "\\\""; break;
        case '\\': out += "\\\\"; break;
        case '\b': out += "\\b"; break;
        case '\f': out += "\\f"; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        default:
            if (ch < 0x20u) {
                char buf[8];
                std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned>(ch));
                out += buf;
            } else {
                out.push_back(static_cast<char>(ch));
            }
            break;
        }
    }
    out.push_back('"');
}

void write_jcs_recursive(std::string &out, const Value &val) {
    if (val.is_null()) {
        out += "null";
    } else if (const auto *b = std::get_if<bool>(&val.data)) {
        out += (*b ? "true" : "false");
    } else if (const auto *n = std::get_if<NumberVal>(&val.data)) {
        out += format_jcs_number(n->as_double, n->as_int, n->is_int);
    } else if (const auto *s = std::get_if<std::string>(&val.data)) {
        escape_jcs_string(out, *s);
    } else if (const auto *arr = std::get_if<Array>(&val.data)) {
        out.push_back('[');
        for (std::size_t i = 0; i < arr->size(); ++i) {
            if (i > 0) out.push_back(',');
            write_jcs_recursive(out, (*arr)[i]);
        }
        out.push_back(']');
    } else if (const auto *obj = std::get_if<Object>(&val.data)) {
        std::vector<const std::pair<std::string, Value> *> ptrs;
        ptrs.reserve(obj->size());
        for (const auto &kv : *obj) ptrs.push_back(&kv);
        std::sort(ptrs.begin(), ptrs.end(), [](const auto *lhs, const auto *rhs) {
            return utf16_key_less(lhs->first, rhs->first);
        });
        out.push_back('{');
        for (std::size_t i = 0; i < ptrs.size(); ++i) {
            if (i > 0) out.push_back(',');
            escape_jcs_string(out, ptrs[i]->first);
            out.push_back(':');
            write_jcs_recursive(out, ptrs[i]->second);
        }
        out.push_back('}');
    }
}

void write_pretty_recursive(std::string &out, const Value &val, int indent) {
    if (const auto *arr = std::get_if<Array>(&val.data)) {
        if (arr->empty()) {
            out += "[]";
            return;
        }
        out += "[\n";
        for (std::size_t i = 0; i < arr->size(); ++i) {
            out.append(indent + 2, ' ');
            write_pretty_recursive(out, (*arr)[i], indent + 2);
            if (i + 1 < arr->size()) out.push_back(',');
            out.push_back('\n');
        }
        out.append(indent, ' ');
        out.push_back(']');
    } else if (const auto *obj = std::get_if<Object>(&val.data)) {
        if (obj->empty()) {
            out += "{}";
            return;
        }
        std::vector<const std::pair<std::string, Value> *> ptrs;
        ptrs.reserve(obj->size());
        for (const auto &kv : *obj) ptrs.push_back(&kv);
        std::sort(ptrs.begin(), ptrs.end(), [](const auto *lhs, const auto *rhs) {
            return utf16_key_less(lhs->first, rhs->first);
        });
        out += "{\n";
        for (std::size_t i = 0; i < ptrs.size(); ++i) {
            out.append(indent + 2, ' ');
            escape_jcs_string(out, ptrs[i]->first);
            out += ": ";
            write_pretty_recursive(out, ptrs[i]->second, indent + 2);
            if (i + 1 < ptrs.size()) out.push_back(',');
            out.push_back('\n');
        }
        out.append(indent, ' ');
        out.push_back('}');
    } else {
        write_jcs_recursive(out, val);
    }
}

} // namespace

std::optional<Value> parse(const std::string &input, std::string *error_out) {
    StrictParser parser(input);
    return parser.parse_root(error_out);
}

bool utf16_key_less(const std::string &a, const std::string &b) {
    std::vector<std::uint16_t> ua, ub;
    auto convert = [](const std::string &s, std::vector<std::uint16_t> &out) {
        std::size_t pos = 0;
        while (pos < s.size()) {
            std::uint32_t cp = 0;
            if (!decode_next_utf8(s, pos, cp)) {
                out.push_back(static_cast<unsigned char>(s[pos]));
                ++pos;
                continue;
            }
            if (cp < 0x10000u) {
                out.push_back(static_cast<std::uint16_t>(cp));
            } else {
                const std::uint32_t u = cp - 0x10000u;
                out.push_back(static_cast<std::uint16_t>(0xD800u + (u >> 10)));
                out.push_back(static_cast<std::uint16_t>(0xDC00u + (u & 0x3FFu)));
            }
        }
    };
    convert(a, ua);
    convert(b, ub);
    return std::lexicographical_compare(ua.begin(), ua.end(), ub.begin(), ub.end());
}

std::string format_jcs_number(double v, std::int64_t int_val, bool is_int) {
    if (is_int) {
        return std::to_string(int_val);
    }
    if (!std::isfinite(v)) return "null";
    if (v == 0.0) return "0";
    const std::string sign = (v < 0.0) ? "-" : "";
    const double ax = (v < 0.0) ? -v : v;
    char buf[64]{};
    const auto res = std::to_chars(buf, buf + sizeof(buf), ax);
    std::string raw(buf, res.ptr);

    std::string mant = raw;
    int exp_val = 0;
    const auto epos = raw.find_first_of("eE");
    if (epos != std::string::npos) {
        mant = raw.substr(0, epos);
        exp_val = std::atoi(raw.substr(epos + 1).c_str());
    }
    std::string digits;
    int n = 0;
    const auto dpos = mant.find('.');
    if (dpos != std::string::npos) {
        const std::string ip = mant.substr(0, dpos);
        const std::string fp = mant.substr(dpos + 1);
        digits = ip + fp;
        n = static_cast<int>(ip.size()) + exp_val;
    } else {
        digits = mant;
        n = static_cast<int>(mant.size()) + exp_val;
    }
    std::size_t lead = 0;
    while (lead < digits.size() && digits[lead] == '0') ++lead;
    digits.erase(0, lead);
    n -= static_cast<int>(lead);
    while (!digits.empty() && digits.back() == '0') digits.pop_back();
    if (digits.empty()) return "0";

    const int k = static_cast<int>(digits.size());
    if (k <= n && n <= 21) {
        return sign + digits + std::string(static_cast<std::size_t>(n - k), '0');
    }
    if (0 < n && n <= 21) {
        return sign + digits.substr(0, static_cast<std::size_t>(n)) + "." + digits.substr(static_cast<std::size_t>(n));
    }
    if (-6 < n && n <= 0) {
        return sign + "0." + std::string(static_cast<std::size_t>(-n), '0') + digits;
    }
    const int exp_out = n - 1;
    std::string mant_out = (k == 1) ? digits : (digits.substr(0, 1) + "." + digits.substr(1));
    return sign + mant_out + (exp_out >= 0 ? "e+" : "e") + std::to_string(exp_out);
}

std::string serialize_jcs(const Value &val) {
    std::string out;
    write_jcs_recursive(out, val);
    return out;
}

std::string serialize_pretty(const Value &val, int indent) {
    std::string out;
    write_pretty_recursive(out, val, indent);
    out.push_back('\n');
    return out;
}

std::string jcs_sha256_hex(const Value &val) {
    const std::string jcs = serialize_jcs(val);
    return lab::sha256_hex(jcs.data(), jcs.size());
}

} // namespace json

std::string generate_uuid_v4() {
    std::array<std::uint8_t, 16> bytes{};
    bool ok = false;
#ifdef _WIN32
    if (BCryptGenRandom(nullptr, bytes.data(), static_cast<ULONG>(bytes.size()), BCRYPT_USE_SYSTEM_PREFERRED_RNG) == 0) {
        ok = true;
    }
#else
    std::ifstream urand("/dev/urandom", std::ios::binary);
    if (urand.is_open() && urand.read(reinterpret_cast<char *>(bytes.data()), bytes.size())) {
        ok = true;
    }
#endif
    if (!ok) {
        std::random_device rd;
        for (std::size_t i = 0; i < 16; i += 4) {
            const std::uint32_t w = rd() ^ static_cast<std::uint32_t>(
                std::chrono::high_resolution_clock::now().time_since_epoch().count() + i * 2654435761u);
            bytes[i] = static_cast<std::uint8_t>(w & 0xffu);
            bytes[i + 1] = static_cast<std::uint8_t>((w >> 8) & 0xffu);
            bytes[i + 2] = static_cast<std::uint8_t>((w >> 16) & 0xffu);
            bytes[i + 3] = static_cast<std::uint8_t>((w >> 24) & 0xffu);
        }
    }
    bytes[6] = static_cast<std::uint8_t>((bytes[6] & 0x0Fu) | 0x40u); // RFC 9562 version 4
    bytes[8] = static_cast<std::uint8_t>((bytes[8] & 0x3Fu) | 0x80u); // RFC 9562 variant
    char buf[40]{};
    std::snprintf(buf, sizeof(buf),
                  "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x",
                  bytes[0], bytes[1], bytes[2], bytes[3],
                  bytes[4], bytes[5],
                  bytes[6], bytes[7],
                  bytes[8], bytes[9],
                  bytes[10], bytes[11], bytes[12], bytes[13], bytes[14], bytes[15]);
    return std::string(buf);
}

bool is_valid_uuid(const std::string &s) {
    if (s.size() != 36) return false;
    for (std::size_t i = 0; i < 36; ++i) {
        if (i == 8 || i == 13 || i == 18 || i == 23) {
            if (s[i] != '-') return false;
        } else {
            if (!std::isxdigit(static_cast<unsigned char>(s[i]))) return false;
        }
    }
    return true;
}

bool is_unit_quaternion_wxyz(const std::array<double, 4> &q, double tol) {
    for (double c : q) {
        if (!std::isfinite(c)) return false;
    }
    const double n2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    return std::abs(n2 - 1.0) <= tol;
}

std::array<double, 4> euler_deg_to_quat_wxyz(double roll_deg, double pitch_deg, double yaw_deg) {
    constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;
    const double rx = 0.5 * roll_deg * kDeg2Rad;
    const double ry = 0.5 * pitch_deg * kDeg2Rad;
    const double rz = 0.5 * yaw_deg * kDeg2Rad;
    const double cx = std::cos(rx), sx = std::sin(rx);
    const double cy = std::cos(ry), sy = std::sin(ry);
    const double cz = std::cos(rz), sz = std::sin(rz);
    return {
        cx * cy * cz + sx * sy * sz,
        sx * cy * cz - cx * sy * sz,
        cx * sy * cz + sx * cy * sz,
        cx * cy * sz - sx * sy * cz,
    };
}

std::array<double, 3> quat_wxyz_to_euler_deg(const std::array<double, 4> &q) {
    constexpr double kRad2Deg = 180.0 / 3.14159265358979323846;
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    const double sinr = 2.0 * (w * x + y * z);
    const double cosr = 1.0 - 2.0 * (x * x + y * y);
    const double roll = std::atan2(sinr, cosr);
    const double sinp = std::clamp(2.0 * (w * y - z * x), -1.0, 1.0);
    const double pitch = std::asin(sinp);
    const double siny = 2.0 * (w * z + x * y);
    const double cosy = 1.0 - 2.0 * (y * y + z * z);
    const double yaw = std::atan2(siny, cosy);
    return {roll * kRad2Deg, pitch * kRad2Deg, yaw * kRad2Deg};
}

std::array<double, 4> quat_multiply_wxyz(const std::array<double, 4> &a, const std::array<double, 4> &b) {
    return {
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    };
}

std::array<double, 3> quat_rotate_wxyz(const std::array<double, 4> &q, const std::array<double, 3> &v) {
    const double qw = q[0], qx = q[1], qy = q[2], qz = q[3];
    const double tx = 2.0 * (qy * v[2] - qz * v[1]);
    const double ty = 2.0 * (qz * v[0] - qx * v[2]);
    const double tz = 2.0 * (qx * v[1] - qy * v[0]);
    return {
        v[0] + qw * tx + (qy * tz - qz * ty),
        v[1] + qw * ty + (qz * tx - qx * tz),
        v[2] + qw * tz + (qx * ty - qy * tx),
    };
}

FileWriteResult atomic_write_file(
    const std::filesystem::path &destination,
    const std::string &content,
    const TransactionalFaultHook *fault_hook) {
    static std::atomic<std::uint64_t> tmp_seq{1};
    std::error_code ec;
    const auto parent = destination.parent_path();
    if (!parent.empty()) {
        std::filesystem::create_directories(parent, ec);
        if (ec) {
            return {false, "Failed to create target directory: " + ec.message()};
        }
    }
    const std::uint64_t seq = tmp_seq.fetch_add(1);
#ifdef _WIN32
    const unsigned long pid = static_cast<unsigned long>(GetCurrentProcessId());
#else
    const unsigned long pid = static_cast<unsigned long>(getpid());
#endif
    const auto tmp_name = "." + destination.filename().string() + ".tmp." + std::to_string(pid) + "." + std::to_string(seq);
    const auto tmp_path = (parent.empty() ? std::filesystem::path(".") : parent) / tmp_name;

    auto cleanup_tmp = [&]() {
        std::error_code rm_ec;
        std::filesystem::remove(tmp_path, rm_ec);
    };

#ifdef _WIN32
    const std::wstring tmp_w = tmp_path.wstring();
    const std::wstring dst_w = destination.wstring();
    HANDLE h = CreateFileW(tmp_w.c_str(), GENERIC_WRITE, FILE_SHARE_READ, nullptr, CREATE_NEW, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (h == INVALID_HANDLE_VALUE) {
        return {false, "CreateFileW temp file failed"};
    }
    std::size_t written_total = 0;
    while (written_total < content.size()) {
        const DWORD chunk = static_cast<DWORD>(std::min<std::size_t>(1048576, content.size() - written_total));
        DWORD written_now = 0;
        if (!WriteFile(h, content.data() + written_total, chunk, &written_now, nullptr) || written_now == 0) {
            CloseHandle(h);
            cleanup_tmp();
            return {false, "WriteFile failed on temp file"};
        }
        written_total += written_now;
    }
    if (fault_hook && fault_hook->fail_at == TransactionalFaultHook::Stage::AfterTempWriteBeforeSync) {
        CloseHandle(h);
        cleanup_tmp();
        return {false, "Simulated fault after temp write before sync"};
    }
    if (!FlushFileBuffers(h)) {
        CloseHandle(h);
        cleanup_tmp();
        return {false, "FlushFileBuffers failed"};
    }
    CloseHandle(h);
    if (fault_hook && fault_hook->fail_at == TransactionalFaultHook::Stage::BeforeAtomicReplace) {
        cleanup_tmp();
        return {false, "Simulated fault before atomic replace"};
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(300);
    bool replaced = false;
    DWORD last_err = 0;
    while (true) {
        const bool dst_exists = std::filesystem::exists(destination, ec);
        if (dst_exists) {
            if (ReplaceFileW(dst_w.c_str(), tmp_w.c_str(), nullptr, REPLACEFILE_IGNORE_MERGE_ERRORS, nullptr, nullptr)) {
                replaced = true;
                break;
            }
            last_err = GetLastError();
            if (last_err == ERROR_FILE_NOT_FOUND) {
                if (MoveFileExW(tmp_w.c_str(), dst_w.c_str(), MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH)) {
                    replaced = true;
                    break;
                }
                last_err = GetLastError();
            }
        } else {
            if (MoveFileExW(tmp_w.c_str(), dst_w.c_str(), MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH)) {
                replaced = true;
                break;
            }
            last_err = GetLastError();
        }
        if ((last_err == ERROR_SHARING_VIOLATION || last_err == ERROR_ACCESS_DENIED) &&
            std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }
        break;
    }
    if (!replaced) {
        cleanup_tmp();
        return {false, "Atomic replace failed (Win32 error " + std::to_string(last_err) + ")"};
    }
    return {true, ""};
#else
    const int fd = ::open(tmp_path.c_str(), O_WRONLY | O_CREAT | O_EXCL, 0644);
    if (fd < 0) {
        return {false, "Failed to create unique temp file"};
    }
    std::size_t off = 0;
    while (off < content.size()) {
        const ssize_t n = ::write(fd, content.data() + off, content.size() - off);
        if (n <= 0) {
            ::close(fd);
            cleanup_tmp();
            return {false, "POSIX write failed on temp file"};
        }
        off += static_cast<std::size_t>(n);
    }
    if (fault_hook && fault_hook->fail_at == TransactionalFaultHook::Stage::AfterTempWriteBeforeSync) {
        ::close(fd);
        cleanup_tmp();
        return {false, "Simulated fault after temp write before sync"};
    }
    if (::fsync(fd) != 0) {
        ::close(fd);
        cleanup_tmp();
        return {false, "POSIX fsync failed"};
    }
    ::close(fd);
    if (fault_hook && fault_hook->fail_at == TransactionalFaultHook::Stage::BeforeAtomicReplace) {
        cleanup_tmp();
        return {false, "Simulated fault before atomic replace"};
    }
    if (::rename(tmp_path.c_str(), destination.c_str()) != 0) {
        cleanup_tmp();
        return {false, "POSIX rename failed"};
    }
    const int dfd = ::open((parent.empty() ? std::filesystem::path(".") : parent).c_str(), O_RDONLY);
    if (dfd >= 0) {
        ::fsync(dfd);
        ::close(dfd);
    }
    return {true, ""};
#endif
}

bool verify_safe_relative_asset_path(
    const std::filesystem::path &root_dir,
    const std::string &rel_path,
    std::string *error_out) {
    if (rel_path.empty()) {
        if (error_out) *error_out = "Empty relative asset path";
        return false;
    }
    if (rel_path.find('\\') != std::string::npos || rel_path.front() == '/' ||
        (rel_path.size() >= 2 && rel_path[1] == ':')) {
        if (error_out) *error_out = "Absolute or backslash asset path rejected: " + rel_path;
        return false;
    }
    const std::filesystem::path rp(rel_path);
    if (rp.is_absolute()) {
        if (error_out) *error_out = "Absolute asset path rejected: " + rel_path;
        return false;
    }
    std::filesystem::path cur = root_dir;
    for (const auto &seg : rp) {
        const std::string s = seg.string();
        if (s.empty() || s == "." || s == "..") {
            if (error_out) *error_out = "Path traversal segment rejected in asset path: " + rel_path;
            return false;
        }
        cur /= seg;
        std::error_code ec;
        if (std::filesystem::is_symlink(cur, ec)) {
            if (error_out) *error_out = "Symlink rejected along asset path: " + cur.string();
            return false;
        }
#ifdef _WIN32
        const DWORD attrs = GetFileAttributesW(cur.wstring().c_str());
        if (attrs != INVALID_FILE_ATTRIBUTES && (attrs & FILE_ATTRIBUTE_REPARSE_POINT) != 0) {
            if (error_out) *error_out = "Win32 reparse point / junction rejected along asset path: " + cur.string();
            return false;
        }
#endif
    }
    return true;
}

bool verify_document_assets_safe(
    const json::Value &doc_v2,
    const std::filesystem::path &asset_root,
    std::string *error_category_out,
    std::string *error_detail_out) {
    const auto *geom = doc_v2.find("geometry");
    if (!geom) return true;
    const auto *assets = geom->find("assets");
    if (!assets) return true;
    const auto *arr = assets->as_array();
    if (!arr) {
        if (error_category_out) *error_category_out = "invalid_project";
        if (error_detail_out) *error_detail_out = "geometry.assets must be an array";
        return false;
    }
    for (const auto &item : *arr) {
        const auto *rel_v = item.find("path");
        const auto *sha_v = item.find("sha256");
        if (!rel_v || !rel_v->is_string() || !sha_v || !sha_v->is_string()) {
            if (error_category_out) *error_category_out = "invalid_project";
            if (error_detail_out) *error_detail_out = "Asset record missing path or sha256";
            return false;
        }
        const std::string rel = rel_v->get_string();
        const std::string expected_sha = sha_v->get_string();
        std::string path_err;
        if (!verify_safe_relative_asset_path(asset_root, rel, &path_err)) {
            if (error_category_out) *error_category_out = "corrupt_asset";
            if (error_detail_out) *error_detail_out = path_err;
            return false;
        }
        const auto full = asset_root / std::filesystem::path(rel);
        std::error_code ec;
        if (!std::filesystem::exists(full, ec)) {
            if (error_category_out) *error_category_out = "missing_asset";
            if (error_detail_out) *error_detail_out = "Missing asset: " + rel;
            return false;
        }
        if (!std::filesystem::is_regular_file(full, ec)) {
            if (error_category_out) *error_category_out = "corrupt_asset";
            if (error_detail_out) *error_detail_out = "Asset is not a regular file: " + rel;
            return false;
        }
        std::ifstream ifs(full, std::ios::binary);
        if (!ifs.is_open()) {
            if (error_category_out) *error_category_out = "missing_asset";
            if (error_detail_out) *error_detail_out = "Cannot open asset: " + rel;
            return false;
        }
        std::string bytes((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
        if (sha256_hex_str(bytes) != expected_sha) {
            if (error_category_out) *error_category_out = "corrupt_asset";
            if (error_detail_out) *error_detail_out = "Asset SHA-256 mismatch for " + rel;
            return false;
        }
    }
    return true;
}

std::filesystem::path resolve_writable_state_dir(
    const std::filesystem::path &preferred_root,
    const std::string &subdir) {
    auto try_writable = [](const std::filesystem::path &dir) -> bool {
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        if (ec) return false;
        const auto probe = dir / ".write_probe.tmp";
        std::ofstream ofs(probe, std::ios::binary | std::ios::trunc);
        if (!ofs.is_open()) return false;
        ofs << "ok";
        ofs.close();
        const bool good = !ofs.fail();
        std::filesystem::remove(probe, ec);
        return good;
    };
    const auto primary = preferred_root / ".local" / subdir;
    if (try_writable(primary)) return primary;

    std::filesystem::path fallback;
#ifdef _WIN32
    if (const char *lad = std::getenv("LOCALAPPDATA")) {
        fallback = std::filesystem::path(lad) / "AerodynamicsLab" / subdir;
    } else
#endif
    if (const char *xdg = std::getenv("XDG_STATE_HOME")) {
        fallback = std::filesystem::path(xdg) / "aerodynamics-lab" / subdir;
    } else if (const char *home = std::getenv("HOME")) {
        fallback = std::filesystem::path(home) / ".local" / "state" / "aerodynamics-lab" / subdir;
    } else {
        std::error_code ec;
        fallback = std::filesystem::temp_directory_path(ec) / "aerodynamics-lab" / subdir;
    }
    std::error_code ec;
    std::filesystem::create_directories(fallback, ec);
    return fallback;
}

DocumentClassification classify_native_family_enum(int family_enum) {
    switch (family_enum) {
    case 0: return {"multirotor", "", "", 0};
    case 1: return {"fixed_wing", "", "", 1};
    case 2: return {"helicopter", "", "", 2};
    case 3: return {"vtol", "", "", 3};
    case 4: return {"component_part", "custom_part", "", 4};
    case 5: return {"multirotor", "", "benchmark_200", 5};
    case 6: return {"seaplane", "", "", 6};
    case 7: return {"jet", "", "", 7};
    case 8: return {"insect_flapper", "", "", 8};
    case 9: return {"morphing_wing", "", "", 9};
    case 10: return {"cargo_uav", "", "", 10};
    case 11: return {"tailsitter", "", "", 11};
    case 12: return {"flying_wing", "", "", 12};
    case 13: return {"rocket_spacecraft", "", "", 13};
    case 14: return {"airliner", "", "", 14};
    case 15: return {"human_scale", "", "", 15};
    case 16: return {"multirotor", "", "benchmark_2000", 16};
    default: return {"multirotor", "", "", 0};
    }
}

int native_family_enum_from_classification(
    const std::string &vehicle_family,
    const std::string &design_template,
    const std::string &benchmark_preset,
    int fallback_enum) {
    if (benchmark_preset == "benchmark_2000") return 16;
    if (benchmark_preset == "benchmark_200") return 5;
    if (design_template == "custom_part" || vehicle_family == "component_part" || vehicle_family == "custom_part") return 4;
    if (vehicle_family == "multirotor") return 0;
    if (vehicle_family == "fixed_wing") return 1;
    if (vehicle_family == "helicopter") return 2;
    if (vehicle_family == "vtol") return 3;
    if (vehicle_family == "seaplane") return 6;
    if (vehicle_family == "jet") return 7;
    if (vehicle_family == "insect_flapper") return 8;
    if (vehicle_family == "morphing_wing") return 9;
    if (vehicle_family == "cargo_uav") return 10;
    if (vehicle_family == "tailsitter") return 11;
    if (vehicle_family == "flying_wing") return 12;
    if (vehicle_family == "rocket_spacecraft") return 13;
    if (vehicle_family == "airliner") return 14;
    if (vehicle_family == "human_scale") return 15;
    return fallback_enum;
}

std::string compute_v2_engineering_input_sha256(const json::Value &doc_v2) {
    static constexpr const char *kSections[] = {
        "schema_id", "document_version", "conventions", "classification",
        "vehicle_params", "environment", "powertrain_selection", "discipline_params",
        "part_studio", "assembly", "composite_layup", "boundary_conditions",
        "solver_config", "control_graph", "geometry", "experiment",
    };
    json::Value subset{json::Object{}};
    for (const char *k : kSections) {
        if (const auto *v = doc_v2.find(k)) {
            subset.set(k, *v);
        }
    }
    return json::jcs_sha256_hex(subset);
}

void reconcile_v2_evidence_staleness(json::Value &doc_v2) {
    const std::string cur_hash = compute_v2_engineering_input_sha256(doc_v2);
    auto *evs = doc_v2.find_mut("evidence_records");
    if (!evs || !evs->is_array()) return;
    auto &arr = std::get<json::Array>(evs->data);
    for (auto &rec : arr) {
        auto *st = rec.find_mut("status");
        const auto *eh = rec.find("engineering_input_sha256");
        if (st && st->get_string() == "CURRENT") {
            if (!eh || eh->get_string() != cur_hash) {
                *st = json::Value("STALE");
            }
        }
    }
}

bool validate_v2_assembly_and_graphs(const json::Value &doc_v2, std::string *error_out) {
    const auto *assem = doc_v2.find("assembly");
    if (assem && assem->is_object()) {
        std::set<std::string> def_ids;
        if (const auto *defs = assem->find("part_definitions")) {
            if (const auto *da = defs->as_array()) {
                for (const auto &d : *da) {
                    const std::string id = d.find("part_def_id") ? d.find("part_def_id")->get_string() : "";
                    if (id.empty() || !def_ids.insert(id).second) {
                        if (error_out) *error_out = "Duplicate or empty part_def_id in assembly";
                        return false;
                    }
                }
            }
        }
        std::map<std::string, std::string> inst_parent;
        if (const auto *insts = assem->find("instances")) {
            if (const auto *ia = insts->as_array()) {
                for (const auto &inst : *ia) {
                    const std::string id = inst.find("instance_id") ? inst.find("instance_id")->get_string() : "";
                    const std::string pid = inst.find("part_def_id") ? inst.find("part_def_id")->get_string() : "";
                    if (id.empty() || pid.empty() || def_ids.find(pid) == def_ids.end()) {
                        if (error_out) *error_out = "Assembly instance references missing part_def_id";
                        return false;
                    }
                    if (inst_parent.count(id)) {
                        if (error_out) *error_out = "Duplicate assembly instance_id: " + id;
                        return false;
                    }
                    if (const auto *qv = inst.find("orientation_wxyz")) {
                        if (const auto *qa = qv->as_array(); !qa || qa->size() != 4) {
                            if (error_out) *error_out = "Invalid orientation_wxyz array on instance " + id;
                            return false;
                        } else {
                            std::array<double, 4> q{};
                            for (int k = 0; k < 4; ++k) {
                                if (!(*qa)[k].try_double(q[k])) {
                                    if (error_out) *error_out = "Non-numeric quaternion component";
                                    return false;
                                }
                            }
                            if (!is_unit_quaternion_wxyz(q)) {
                                if (error_out) *error_out = "Non-unit orientation quaternion on instance " + id;
                                return false;
                            }
                        }
                    }
                    const auto *pv = inst.find("parent_instance_id");
                    inst_parent[id] = (pv && pv->is_string()) ? pv->get_string() : "";
                }
                for (const auto &[id, _] : inst_parent) {
                    std::set<std::string> seen{id};
                    std::string cur = inst_parent[id];
                    while (!cur.empty()) {
                        if (!inst_parent.count(cur)) {
                            if (error_out) *error_out = "Missing parent_instance_id: " + cur;
                            return false;
                        }
                        if (!seen.insert(cur).second) {
                            if (error_out) *error_out = "Containment cycle in assembly.instances involving " + cur;
                            return false;
                        }
                        cur = inst_parent[cur];
                    }
                }
            }
        }
        std::map<std::string, std::string> body_parent;
        if (const auto *bodies = assem->find("bodies")) {
            if (const auto *ba = bodies->as_array()) {
                for (const auto &b : *ba) {
                    const std::string id = b.find("id") ? b.find("id")->get_string() : "";
                    if (id.empty() || body_parent.count(id)) {
                        if (error_out) *error_out = "Duplicate or empty rigid body id";
                        return false;
                    }
                    const auto *pv = b.find("parent_body_id");
                    body_parent[id] = (pv && pv->is_string()) ? pv->get_string() : "";
                }
                for (const auto &[id, _] : body_parent) {
                    std::set<std::string> seen{id};
                    std::string cur = body_parent[id];
                    while (!cur.empty()) {
                        if (!body_parent.count(cur)) {
                            if (error_out) *error_out = "Missing parent_body_id: " + cur;
                            return false;
                        }
                        if (!seen.insert(cur).second) {
                            if (error_out) *error_out = "Containment cycle in assembly.bodies involving " + cur;
                            return false;
                        }
                        cur = body_parent[cur];
                    }
                }
            }
        }
        if (const auto *mates = assem->find("mechanical_mates")) {
            if (const auto *ma = mates->as_array()) {
                for (const auto &m : *ma) {
                    const std::string pb = m.find("parent_body") ? m.find("parent_body")->get_string() : "";
                    const std::string cb = m.find("child_body") ? m.find("child_body")->get_string() : "";
                    if (pb.empty() || cb.empty() || pb == cb) {
                        if (error_out) *error_out = "Invalid or self-referential mechanical mate";
                        return false;
                    }
                    if (!body_parent.empty() && (!body_parent.count(pb) || !body_parent.count(cb))) {
                        if (error_out) *error_out = "Mechanical mate references unknown rigid body";
                        return false;
                    }
                }
            }
        }
    }
    if (const auto *cg = doc_v2.find("control_graph")) {
        if (const auto *nodes = cg->find("nodes")) {
            if (const auto *na = nodes->as_array()) {
                std::set<int> ids;
                for (const auto &n : *na) {
                    int nid = -1;
                    if (!n.find("id") || !n.find("id")->try_int(nid) || nid < 0 || !ids.insert(nid).second) {
                        if (error_out) *error_out = "Duplicate or invalid control graph node id";
                        return false;
                    }
                }
            }
        }
    }
    return true;
}

DocumentValidationResult normalize_to_v2_document(const json::Value &parsed_root, json::Value &out_v2) {
    DocumentValidationResult res;
    if (!parsed_root.is_object()) {
        res.error_category = "corrupt_document";
        res.error_message = "Document root must be a JSON object";
        return res;
    }

    constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;
    const auto *ver_v = parsed_root.find("document_version");
    const std::string doc_ver = ver_v ? ver_v->get_string("") : "";

    auto build_conventions = []() {
        json::Value conv{json::Object{}};
        conv.set("units", "SI");
        conv.set("world_frame", "local_right_handed_z_up");
        conv.set("quaternion_order", "wxyz");
        conv.set("rotation_convention", "active_hamilton");
        conv.set("length_unit", "m");
        conv.set("mass_unit", "kg");
        conv.set("time_unit", "s");
        conv.set("angle_unit", "rad");
        conv.set("temperature_unit", "K");
        conv.set("pressure_unit", "Pa");
        conv.set("force_unit", "N");
        return conv;
    };

    if (doc_ver == "2.0") {
        const auto *meta = parsed_root.find("metadata");
        if (!meta || !meta->is_object()) {
            res.error_category = "invalid_project";
            res.error_message = "v2.0 document missing metadata object";
            return res;
        }
        const std::string pid = meta->find("project_id") ? meta->find("project_id")->get_string() : "";
        const std::string rid = meta->find("revision_id") ? meta->find("revision_id")->get_string() : "";
        const std::string name = meta->find("name") ? meta->find("name")->get_string() : "";
        if (!is_valid_uuid(pid) || !is_valid_uuid(rid) || name.empty()) {
            res.error_category = "invalid_project";
            res.error_message = "v2.0 document requires valid project_id, revision_id, and non-empty name";
            return res;
        }
        std::string g_err;
        if (!validate_v2_assembly_and_graphs(parsed_root, &g_err)) {
            res.error_category = "invalid_project";
            res.error_message = g_err;
            return res;
        }
        out_v2 = parsed_root;
        reconcile_v2_evidence_staleness(out_v2);
        res.ok = true;
        return res;
    }

    if (!doc_ver.empty() && doc_ver != "1.0") {
        res.error_category = "incompatible_version";
        res.error_message = "Unsupported document_version '" + doc_ver + "'";
        return res;
    }

    const std::string schema_ver = parsed_root.find("schema_version") ? parsed_root.find("schema_version")->get_string("") : "";
    const bool is_v1 = (doc_ver == "1.0");
    const bool is_legacy_01 = (doc_ver.empty() && schema_ver == "0.1");
    const bool is_flat = (doc_ver.empty() && !is_legacy_01 && parsed_root.find("aircraft_family") != nullptr);

    if (!is_v1 && !is_legacy_01 && !is_flat) {
        res.error_category = "incompatible_version";
        res.error_message = "Unrecognized engineering document format";
        return res;
    }

    json::Value doc{json::Object{}};
    doc.set("schema_id", "aeroforge.engineering_document.v2");
    doc.set("document_version", "2.0");
    doc.set("conventions", build_conventions());

    std::string pid = generate_uuid_v4();
    bool migrated_v5 = false;
    if (is_v1 && parsed_root.find("id") && is_valid_uuid(parsed_root.find("id")->get_string())) {
        pid = parsed_root.find("id")->get_string();
        if (pid.size() >= 15 && pid[14] == '5') migrated_v5 = true;
    }
    const std::string name = parsed_root.find("name") ? parsed_root.find("name")->get_string("Migrated Project") : "Migrated Project";
    if (name.empty()) {
        res.error_category = "invalid_project";
        res.error_message = "Project name must be non-empty";
        return res;
    }

    json::Value meta{json::Object{}};
    meta.set("project_id", pid);
    meta.set("name", name);
    meta.set("document_revision", 1);
    meta.set("revision_id", generate_uuid_v4());
    meta.set("parent_revision_id", nullptr);
    meta.set("forked_from_project_id", nullptr);
    meta.set("forked_from_revision_id", nullptr);
    meta.set("author", "lead_eng");
    meta.set("migrated_from_version", is_v1 ? "1.0" : (is_legacy_01 ? "0.1" : "native-flat-1.x"));
    meta.set("legacy_uuid5_migrated", migrated_v5);
    doc.set("metadata", std::move(meta));

    const std::string fam_in = parsed_root.find("aircraft_family") ? parsed_root.find("aircraft_family")->get_string("multirotor") : "multirotor";
    int fam_enum = native_family_enum_from_classification(fam_in, "", "", -1);
    if (fam_enum < 0) {
        res.error_category = "invalid_project";
        res.error_message = "Unsupported aircraft_family: " + fam_in;
        return res;
    }
    const auto cls = classify_native_family_enum(fam_enum);
    json::Value clsv{json::Object{}};
    clsv.set("vehicle_family", cls.vehicle_family);
    if (cls.design_template.empty()) clsv.set("design_template", nullptr); else clsv.set("design_template", cls.design_template);
    if (cls.benchmark_preset.empty()) clsv.set("benchmark_preset", nullptr); else clsv.set("benchmark_preset", cls.benchmark_preset);
    clsv.set("native_family_enum", cls.native_family_enum);
    doc.set("classification", std::move(clsv));

    // Helper for strict numeric copy with range check
    auto read_d = [](const json::Value &obj, const char *k, double def, bool *ok = nullptr) -> double {
        const auto *v = obj.find(k);
        if (!v) return def;
        double d = def;
        if (!v->try_double(d)) {
            if (ok) *ok = false;
            return def;
        }
        return d;
    };
    auto read_i = [](const json::Value &obj, const char *k, int def, bool *ok = nullptr) -> int {
        const auto *v = obj.find(k);
        if (!v) return def;
        int i = def;
        if (!v->try_int(i)) {
            if (ok) *ok = false;
            return def;
        }
        return i;
    };

    bool num_ok = true;
    json::Value vp{json::Object{}};
    int n_rotors = parsed_root.find("n_rotors") ? read_i(parsed_root, "n_rotors", 4, &num_ok)
                                               : read_i(parsed_root, "rotor_count", 4, &num_ok);
    if (is_legacy_01 || (is_v1 && parsed_root.find("vehicle"))) {
        if (const auto *r = parsed_root.find("rotors"); r && r->as_array() && !r->as_array()->empty()) {
            n_rotors = static_cast<int>(r->as_array()->size());
        }
        if (const auto *veh = parsed_root.find("vehicle"); veh && veh->find("rotors")) {
            if (const auto *vr = veh->find("rotors")->as_array(); vr && !vr->empty()) {
                n_rotors = static_cast<int>(vr->size());
            }
        }
    }
    vp.set("rotor_count", n_rotors);
    vp.set("arm_length_m", read_d(parsed_root, "arm_length_m", 0.300, &num_ok));
    vp.set("frame_width_m", read_d(parsed_root, "frame_width_m", 0.145, &num_ok));
    vp.set("hub_height_m", read_d(parsed_root, "hub_height_m", 0.048, &num_ok));
    vp.set("prop_diameter_m", read_d(parsed_root, "prop_diameter_m", 0.381, &num_ok));
    vp.set("prop_pitch_rad", read_d(parsed_root, "prop_pitch_deg", 16.0, &num_ok) * kDeg2Rad);
    vp.set("prop_blades", read_i(parsed_root, "prop_blades", 2, &num_ok));
    vp.set("vtol_tilt_rad", read_d(parsed_root, "vtol_tilt_deg", 0.0, &num_ok) * kDeg2Rad);
    vp.set("wingspan_m", read_d(parsed_root, "wingspan_m", 1.65, &num_ok));
    vp.set("root_chord_m", read_d(parsed_root, "root_chord_m", 0.28, &num_ok));
    vp.set("tip_chord_m", read_d(parsed_root, "tip_chord_m", 0.16, &num_ok));
    vp.set("sweep_rad", read_d(parsed_root, "sweep_deg", 12.0, &num_ok) * kDeg2Rad);
    vp.set("dihedral_rad", read_d(parsed_root, "dihedral_deg", 4.5, &num_ok) * kDeg2Rad);
    vp.set("twist_tip_rad", read_d(parsed_root, "twist_tip_deg", -2.5, &num_ok) * kDeg2Rad);
    vp.set("airfoil_code", parsed_root.find("airfoil_code") ? parsed_root.find("airfoil_code")->get_string("2412") : "2412");
    vp.set("fuselage_length_m", read_d(parsed_root, "fuselage_length_m", 1.12, &num_ok));
    vp.set("fuselage_radius_m", read_d(parsed_root, "fuselage_radius_m", 0.085, &num_ok));
    vp.set("main_rotor_diameter_m", read_d(parsed_root, "main_rotor_diameter_m", 1.48, &num_ok));
    vp.set("tail_boom_length_m", read_d(parsed_root, "tail_boom_length_m", 0.88, &num_ok));
    vp.set("frame_mass_kg", read_d(parsed_root, "frame_mass_kg", 1.20, &num_ok));
    vp.set("motor_mass_kg", read_d(parsed_root, "motor_mass_kg", 0.103, &num_ok));
    vp.set("battery_mass_kg", read_d(parsed_root, "battery_mass_kg", 1.55, &num_ok));
    vp.set("payload_mass_kg", read_d(parsed_root, "payload_mass_kg", 0.35, &num_ok));
    vp.set("fuel_mass_kg", read_d(parsed_root, "fuel_mass_kg", 0.85, &num_ok));
    vp.set("cargo_mass_kg", read_d(parsed_root, "cargo_mass_kg", 1.80, &num_ok));
    vp.set("pilot_mass_kg", read_d(parsed_root, "pilot_mass_kg", 60.0, &num_ok));
    vp.set("battery_capacity_ah", read_d(parsed_root, "battery_capacity_ah", 10.0, &num_ok));
    vp.set("battery_r0_ohm", read_d(parsed_root, "battery_r0_ohm", 0.025, &num_ok));
    vp.set("battery_cells_s", read_i(parsed_root, "battery_cells_s", 6, &num_ok));
    vp.set("rotor_rpm", read_d(parsed_root, "rotor_rpm", 4800.0, &num_ok));
    vp.set("alpha_rad", read_d(parsed_root, "alpha_deg", 5.5, &num_ok) * kDeg2Rad);
    vp.set("airspeed_m_s", read_d(parsed_root, "airspeed_m_s", 18.0, &num_ok));
    vp.set("wing_tc_ratio", read_d(parsed_root, "wing_tc_ratio", 0.09, &num_ok));
    vp.set("screw_size_idx", read_i(parsed_root, "screw_size_idx", 2, &num_ok));
    vp.set("titanium_screws", parsed_root.find("titanium_screws") ? parsed_root.find("titanium_screws")->get_bool(false) : false);
    vp.set("wire_awg", read_i(parsed_root, "wire_awg", 12, &num_ok));
    if (!num_ok || n_rotors < 1 || n_rotors > 32) {
        res.error_category = "invalid_project";
        res.error_message = "Numeric or rotor_count constraint violated during migration";
        return res;
    }
    doc.set("vehicle_params", std::move(vp));

    json::Value env{json::Object{}};
    env.set("world_frame", "local_right_handed_z_up");
    if (is_v1 && parsed_root.find("environment")) {
        const auto &ev1 = *parsed_root.find("environment");
        env.set("ambient_temperature_k", read_d(ev1, "temperature_k", 288.15));
        env.set("pressure_pa", read_d(ev1, "pressure_pa", 101325.0));
        env.set("rain_mm_h", read_d(ev1, "rain_mm_h", 0.0));
        env.set("relative_humidity", read_d(ev1, "relative_humidity", 0.0));
        env.set("snow_water_equivalent_mm_h", read_d(ev1, "snow_water_equivalent_mm_h", 0.0));
        env.set("icing_requested", ev1.find("icing_requested") ? ev1.find("icing_requested")->get_bool(false) : false);
        if (const auto *w = ev1.find("wind_world_m_s")) env.set("wind_world_m_s", *w);
        else env.set("wind_world_m_s", json::Array{0.0, 0.0, 0.0});
    } else {
        env.set("ambient_temperature_k", read_d(parsed_root, "oat_c", 25.0) + 273.15);
        env.set("pressure_pa", 101325.0);
        env.set("altitude_asl_m", read_d(parsed_root, "altitude_asl_m", 0.0));
        env.set("rain_mm_h", read_d(parsed_root, "rain_mm_h", 0.0));
        env.set("wind_world_m_s", json::Array{read_d(parsed_root, "wind_x_m_s", 0.0), read_d(parsed_root, "wind_y_m_s", 0.0), 0.0});
        env.set("turbulence_pct", read_d(parsed_root, "turbulence_pct", 10.0));
    }
    doc.set("environment", std::move(env));

    // Powertrain Selection
    json::Value pws{json::Object{}};
    pws.set("hardware_catalog_idx", read_i(parsed_root, "hardware_catalog_idx", 0, &num_ok));
    pws.set("active_propulsion_part_id", parsed_root.find("active_propulsion_part_id") ? parsed_root.find("active_propulsion_part_id")->get_string("motor_mn3508_kv380") : "motor_mn3508_kv380");
    pws.set("active_battery_part_id", parsed_root.find("active_battery_part_id") ? parsed_root.find("active_battery_part_id")->get_string("bat_6s_10000_hv") : "bat_6s_10000_hv");
    pws.set("motor_cooling_grade", read_i(parsed_root, "motor_cooling_grade", 1, &num_ok));
    pws.set("alt_prop_mode", read_i(parsed_root, "alt_prop_mode", 0, &num_ok));
    pws.set("toroidal_prop_enabled", parsed_root.find("toroidal_prop_enabled") ? parsed_root.find("toroidal_prop_enabled")->get_bool(false) : false);
    pws.set("use_bench_calibration", parsed_root.find("use_bench_calibration") ? parsed_root.find("use_bench_calibration")->get_bool(false) : false);
    pws.set("cal_measured_mass_kg", read_d(parsed_root, "cal_measured_mass_kg", 0.0, &num_ok));
    pws.set("cal_measured_max_thrust_n", read_d(parsed_root, "cal_measured_max_thrust_n", 0.0, &num_ok));
    pws.set("cal_measured_r0_ohm", read_d(parsed_root, "cal_measured_r0_ohm", 0.0, &num_ok));
    pws.set("cal_measured_hover_a", read_d(parsed_root, "cal_measured_hover_a", 0.0, &num_ok));
    doc.set("powertrain_selection", std::move(pws));

    // Discipline Params (explicit SI boundary conversions matching build_document_v2_json)
    json::Value dp{json::Object{}};
    dp.set("mfg_tolerance_pct", read_d(parsed_root, "mfg_tolerance_pct", 5.0, &num_ok));
    dp.set("float_beam_m", read_d(parsed_root, "float_beam_m", 0.14, &num_ok));
    dp.set("float_deadrise_rad", read_d(parsed_root, "float_deadrise_deg", 18.0, &num_ok) * kDeg2Rad);
    dp.set("water_chop_m", read_d(parsed_root, "water_chop_m", 0.04, &num_ok));
    dp.set("jet_throttle_pct", read_d(parsed_root, "jet_throttle_pct", 85.0, &num_ok));
    dp.set("intake_area_m2", read_d(parsed_root, "intake_area_m2", 0.0032, &num_ok));
    dp.set("nozzle_area_ratio", read_d(parsed_root, "nozzle_area_ratio", 1.15, &num_ok));
    dp.set("cable_length_m", read_d(parsed_root, "cable_length_m", 1.20, &num_ok));
    dp.set("payload_released", parsed_root.find("payload_released") ? parsed_root.find("payload_released")->get_bool(false) : false);
    dp.set("transition_pitch_rad", read_d(parsed_root, "transition_pitch_deg", 70.0, &num_ok) * kDeg2Rad);
    dp.set("duct_area_ratio", read_d(parsed_root, "duct_area_ratio", 1.0, &num_ok));
    dp.set("rf_distance_km", read_d(parsed_root, "rf_distance_km", 2.5, &num_ok));
    dp.set("stealth_shaping", parsed_root.find("stealth_shaping") ? parsed_root.find("stealth_shaping")->get_bool(false) : false);
    dp.set("heli_descent_m_s", read_d(parsed_root, "heli_descent_m_s", 0.0, &num_ok));
    dp.set("vortex_generators", parsed_root.find("vortex_generators") ? parsed_root.find("vortex_generators")->get_bool(false) : false);
    dp.set("use_stealth_ram", parsed_root.find("use_stealth_ram") ? parsed_root.find("use_stealth_ram")->get_bool(true) : true);
    dp.set("ram_thickness_m", read_d(parsed_root, "ram_thickness_mm", 1.8, &num_ok) * 1e-3);
    dp.set("lightning_ka", read_d(parsed_root, "lightning_ka", 200.0, &num_ok));
    dp.set("orbit_target_alt_m", read_d(parsed_root, "orbit_target_alt_km", 35786.0, &num_ok) * 1e3);
    dp.set("hyd_pressure_pa", read_d(parsed_root, "hyd_pressure_bar", 207.0, &num_ok) * 1e5);
    dp.set("redundant_fcc_channels", read_i(parsed_root, "redundant_fcc_channels", 3, &num_ok));
    dp.set("initial_crack_m", read_d(parsed_root, "initial_crack_mm", 1.2, &num_ok) * 1e-3);
    dp.set("ehd_voltage_v", read_d(parsed_root, "ehd_voltage_kv", 32.0, &num_ok) * 1e3);
    dp.set("ehd_gap_m", read_d(parsed_root, "ehd_gap_mm", 25.0, &num_ok) * 1e-3);
    dp.set("cyclorotor_rpm", read_d(parsed_root, "cyclorotor_rpm", 1650.0, &num_ok));
    dp.set("rocket_stage1_prop_kg", read_d(parsed_root, "rocket_stage1_prop_kg", 18500.0, &num_ok));
    dp.set("rocket_stage2_prop_kg", read_d(parsed_root, "rocket_stage2_prop_kg", 4200.0, &num_ok));
    dp.set("rocket_isp1_s", read_d(parsed_root, "rocket_isp1_s", 295.0, &num_ok));
    dp.set("rocket_thrust_n", read_d(parsed_root, "rocket_thrust_kn", 340.0, &num_ok) * 1e3);
    dp.set("rocket_nose_radius_m", read_d(parsed_root, "rocket_nose_radius_m", 0.85, &num_ok));
    dp.set("reentry_speed_m_s", read_d(parsed_root, "reentry_speed_km_s", 7.65, &num_ok) * 1e3);
    dp.set("reentry_alt_m", read_d(parsed_root, "reentry_alt_km", 68.0, &num_ok) * 1e3);
    dp.set("jet_afterburner", parsed_root.find("jet_afterburner") ? parsed_root.find("jet_afterburner")->get_bool(false) : false);
    dp.set("jet_ramjet", parsed_root.find("jet_ramjet") ? parsed_root.find("jet_ramjet")->get_bool(false) : false);
    dp.set("rocket_saturn_v_preset", parsed_root.find("rocket_saturn_v_preset") ? parsed_root.find("rocket_saturn_v_preset")->get_bool(false) : false);
    dp.set("human_scale_mode", read_i(parsed_root, "human_scale_mode", 0, &num_ok));
    dp.set("brs_canopy_area_m2", read_d(parsed_root, "brs_canopy_area_m2", 105.0, &num_ok));
    dp.set("brs_deploy_alt_m", read_d(parsed_root, "brs_deploy_alt_m", 80.0, &num_ok));
    dp.set("seat_stroke_m", read_d(parsed_root, "seat_stroke_m", 0.28, &num_ok));
    dp.set("flap_freq_hz", read_d(parsed_root, "flap_freq_hz", 40.0, &num_ok));
    dp.set("stroke_amp_rad", read_d(parsed_root, "stroke_amp_deg", 78.0, &num_ok) * kDeg2Rad);
    dp.set("morph_tuck_pct", read_d(parsed_root, "morph_tuck_pct", 0.0, &num_ok));
    dp.set("wing_asymmetry_diff", read_d(parsed_root, "wing_asymmetry_diff", 0.0, &num_ok));
    dp.set("tail_spread_pct", read_d(parsed_root, "tail_spread_pct", 70.0, &num_ok));
    dp.set("tail_tilt_rad", read_d(parsed_root, "tail_tilt_deg", 5.0, &num_ok) * kDeg2Rad);
    doc.set("discipline_params", std::move(dp));

    // Part Studio (scalar CustomPartParams + legacy freeform_payload)
    json::Value ps{json::Object{}};
    ps.set("part_name", parsed_root.find("part_name") ? parsed_root.find("part_name")->get_string("Custom Motor Arm") : "Custom Motor Arm");
    ps.set("sketch_kind", parsed_root.find("sketch_kind") ? parsed_root.find("sketch_kind")->get_string("rounded_plate") : "rounded_plate");
    ps.set("width_m", read_d(parsed_root, "part_width_m", 0.048, &num_ok));
    ps.set("length_m", read_d(parsed_root, "part_length_m", 0.240, &num_ok));
    ps.set("thickness_m", read_d(parsed_root, "part_thickness_m", 0.012, &num_ok));
    ps.set("hole_radius_m", read_d(parsed_root, "part_hole_radius_m", 0.008, &num_ok));
    ps.set("revolve_360", parsed_root.find("part_revolve_360") ? parsed_root.find("part_revolve_360")->get_bool(false) : false);
    ps.set("circular_pattern_count", read_i(parsed_root, "part_circular_pattern_count", 1, &num_ok));
    ps.set("attach_custom_part", parsed_root.find("attach_custom_part") ? parsed_root.find("attach_custom_part")->get_bool(false) : false);
    if (const auto *ff = parsed_root.find("freeform_payload")) {
        const bool ff_mode = ff->find("freeform_mode") ? ff->find("freeform_mode")->get_bool(false) : false;
        ps.set("freeform_mode", ff_mode);
        if (ff_mode) ps.set("sketch_kind", "freeform_brep");
        ps.set("picked_face_id", read_i(*ff, "picked_face_id", -1));
        if (const auto *fsk = ff->find("freeform_sketch")) ps.set("freeform_sketch", *fsk);
        if (const auto *fts = ff->find("freeform_features"); fts && fts->as_array()) {
            json::Array fts_v2;
            for (const auto &ft : *fts->as_array()) {
                json::Value item = ft;
                item.set("angle_rad", read_d(ft, "angle_deg", 360.0) * kDeg2Rad);
                item.set("step_m", json::Array{read_d(ft, "dx_m", 0.05), read_d(ft, "dy_m", 0.0), read_d(ft, "dz_m", 0.0)});
                fts_v2.push_back(std::move(item));
            }
            ps.set("freeform_features", std::move(fts_v2));
        }
    }
    doc.set("part_studio", std::move(ps));

    // Solver Config
    json::Value scfg{json::Object{}};
    scfg.set("viscous_cfd_closure", read_i(parsed_root, "viscous_cfd_closure", 1, &num_ok));
    scfg.set("viscous_cfd_res", read_i(parsed_root, "viscous_cfd_res", 1, &num_ok));
    scfg.set("viscous_cfd_max_iters", read_i(parsed_root, "viscous_cfd_max_iters", 420, &num_ok));
    scfg.set("viscous_cfd_cont_tol", read_d(parsed_root, "viscous_cfd_cont_tol", 5e-4, &num_ok));
    scfg.set("viscous_cfd_mom_tol", read_d(parsed_root, "viscous_cfd_mom_tol", 1e-3, &num_ok));
    scfg.set("wall_heat_flux_w_m2", read_d(parsed_root, "wall_heat_flux_w_m2", 0.0, &num_ok));
    scfg.set("cfd_turbulence_intensity_pct", read_d(parsed_root, "cfd_turbulence_intensity_pct", 1.5, &num_ok));
    scfg.set("cfd_wall_roughness_m", read_d(parsed_root, "cfd_wall_roughness_mm", 0.0, &num_ok) * 1e-3);
    scfg.set("cfd_outlet_gauge_pa", read_d(parsed_root, "cfd_outlet_gauge_pa", 0.0, &num_ok));
    scfg.set("cfd_include_rotors", parsed_root.find("cfd_include_rotors") ? parsed_root.find("cfd_include_rotors")->get_bool(true) : true);
    scfg.set("nonlinear_fea_mode", read_i(parsed_root, "nonlinear_fea_mode", 2, &num_ok));
    scfg.set("fea_load_factor_g", read_d(parsed_root, "fea_load_factor_g", 4.5, &num_ok));
    if (!num_ok) {
        res.error_category = "invalid_project";
        res.error_message = "Invalid numeric field during legacy flat migration";
        return res;
    }
    doc.set("solver_config", std::move(scfg));

    // Geometry assets (if v1)
    json::Value geom{json::Object{}};
    if (const auto *assets = parsed_root.find("assets")) geom.set("assets", *assets);
    else geom.set("assets", json::Array{});
    doc.set("geometry", std::move(geom));

    // Preserve structural v1 nodes cleanly as part_definitions + assembly.instances
    json::Value assem{json::Object{}};
    json::Array pdefs;
    json::Array insts;
    if (is_v1 && parsed_root.find("vehicle") && parsed_root.find("vehicle")->find("nodes")) {
        std::set<std::string> seen_defs;
        const auto *nodes = parsed_root.find("vehicle")->find("nodes")->as_array();
        if (nodes) {
            for (const auto &nd : *nodes) {
                const std::string iid = nd.find("id") ? nd.find("id")->get_string() : "";
                const std::string comp = nd.find("component_reference") && nd.find("component_reference")->is_string()
                                             ? nd.find("component_reference")->get_string()
                                             : (nd.find("geometry_asset_id") && nd.find("geometry_asset_id")->is_string()
                                                    ? nd.find("geometry_asset_id")->get_string()
                                                    : ("def_" + iid));
                if (seen_defs.insert(comp).second) {
                    json::Value pd{json::Object{}};
                    pd.set("part_def_id", comp);
                    pd.set("catalog_id", comp);
                    pd.set("name", nd.find("name") ? nd.find("name")->get_string(comp) : comp);
                    pdefs.push_back(std::move(pd));
                }
                json::Value ins{json::Object{}};
                ins.set("instance_id", iid);
                ins.set("part_def_id", comp);
                ins.set("name", nd.find("name") ? nd.find("name")->get_string(iid) : iid);
                if (const auto *p = nd.find("parent_id")) ins.set("parent_instance_id", *p); else ins.set("parent_instance_id", nullptr);
                if (const auto *pos = nd.find("position_m")) ins.set("position_m", *pos);
                if (const auto *q = nd.find("orientation_wxyz")) ins.set("orientation_wxyz", *q);
                insts.push_back(std::move(ins));
            }
        }
    }
    // Also preserve legacy inserted_parts / mate_bodies / mechanical_mates from flat library_mates_payload
    if (const auto *lib_pay = parsed_root.find("library_mates_payload")) {
        if (const auto *ips = lib_pay->find("inserted_parts"); ips && ips->as_array()) {
            std::set<std::string> seen_defs;
            for (const auto &ip : *ips->as_array()) {
                const std::string iid = ip.find("instance_id") ? ip.find("instance_id")->get_string("lib_1") : "lib_1";
                const std::string cat = ip.find("catalog_id") ? ip.find("catalog_id")->get_string() : iid;
                const std::string def_id = cat.empty() ? iid : cat;
                if (seen_defs.insert(def_id).second) {
                    json::Value pd{json::Object{}};
                    pd.set("part_def_id", def_id);
                    pd.set("catalog_id", cat);
                    pd.set("name", ip.find("name") ? ip.find("name")->get_string("Standard Part") : "Standard Part");
                    pd.set("category", ip.find("category") ? ip.find("category")->get_string("Motors") : "Motors");
                    pd.set("shape", ip.find("shape") ? ip.find("shape")->get_string("motor_can") : "motor_can");
                    pd.set("mass_kg", read_d(ip, "mass_kg", 0.01));
                    pd.set("od_m", read_d(ip, "od_mm", 20.0) * 1e-3);
                    pd.set("id_m", read_d(ip, "id_mm", 5.0) * 1e-3);
                    pd.set("length_m", read_d(ip, "length_mm", 20.0) * 1e-3);
                    pd.set("width_m", read_d(ip, "width_mm", 20.0) * 1e-3);
                    pd.set("height_m", read_d(ip, "height_mm", 10.0) * 1e-3);
                    pd.set("blades", read_i(ip, "blades", 2));
                    pd.set("pitch_rad", read_d(ip, "pitch_deg", 15.0) * kDeg2Rad);
                    pd.set("provenance", ip.find("provenance") ? ip.find("provenance")->get_string("UNVERIFIED_ESTIMATE") : "UNVERIFIED_ESTIMATE");
                    pdefs.push_back(std::move(pd));
                }
                json::Value ins{json::Object{}};
                ins.set("instance_id", iid);
                ins.set("part_def_id", def_id);
                ins.set("name", ip.find("name") ? ip.find("name")->get_string("Part Instance") : "Part Instance");
                ins.set("attached_body_id", ip.find("attached_body_id") ? ip.find("attached_body_id")->get_string("chassis") : "chassis");
                if (const auto *pm = ip.find("pos_m")) ins.set("position_m", *pm);
                else ins.set("position_m", json::Array{0.0, 0.0, 0.0});
                double rx = 0.0, ry = 0.0, rz = 0.0;
                if (const auto *rm = ip.find("rot_deg"); rm && rm->as_array() && rm->as_array()->size() == 3) {
                    (*rm->as_array())[0].try_double(rx);
                    (*rm->as_array())[1].try_double(ry);
                    (*rm->as_array())[2].try_double(rz);
                }
                const auto q = euler_deg_to_quat_wxyz(rx, ry, rz);
                ins.set("orientation_wxyz", json::Array{q[0], q[1], q[2], q[3]});
                insts.push_back(std::move(ins));
            }
        }
        if (const auto *mb = lib_pay->find("mate_bodies")) assem.set("bodies", *mb); else assem.set("bodies", json::Array{});
        if (const auto *mm = lib_pay->find("mechanical_mates")) assem.set("mechanical_mates", *mm); else assem.set("mechanical_mates", json::Array{});
    } else {
        assem.set("bodies", json::Array{});
        assem.set("mechanical_mates", json::Array{});
    }
    assem.set("part_definitions", std::move(pdefs));
    assem.set("instances", std::move(insts));
    assem.set("electrical_connections", json::Array{});
    doc.set("assembly", std::move(assem));

    if (const auto *cp = parsed_root.find("composite_plies")) {
        json::Value cl{json::Object{}};
        json::Array pl_arr;
        if (const auto *pa = cp->as_array()) {
            for (const auto &pl : *pa) {
                json::Value item{json::Object{}};
                item.set("material", pl.find("material") ? pl.find("material")->get_string("T700_EPOXY_UD") : "T700_EPOXY_UD");
                item.set("angle_rad", read_d(pl, "angle_deg", 0.0) * kDeg2Rad);
                item.set("thickness_m", read_d(pl, "thickness_mm", 0.15) * 1e-3);
                pl_arr.push_back(std::move(item));
            }
        }
        cl.set("plies", std::move(pl_arr));
        doc.set("composite_layup", std::move(cl));
    }

    if (const auto *cn = parsed_root.find("ctrl_nodes")) {
        json::Value cg{json::Object{}};
        cg.set("output_node_id", read_i(parsed_root, "ctrl_output_node_id", 10));
        cg.set("nodes", *cn);
        doc.set("control_graph", std::move(cg));
    }

    json::Value bcs{json::Object{}};
    bcs.set("conformal_mesh_tier", read_i(parsed_root, "conformal_mesh_tier", 1));
    bcs.set("fea_fixed_face_ids", parsed_root.find("fea_fixed_face_ids") ? *parsed_root.find("fea_fixed_face_ids") : json::Value(json::Array{}));
    bcs.set("fea_loaded_face_ids", parsed_root.find("fea_loaded_face_ids") ? *parsed_root.find("fea_loaded_face_ids") : json::Value(json::Array{}));
    bcs.set("cfd_inlet_face_ids", parsed_root.find("cfd_inlet_face_ids") ? *parsed_root.find("cfd_inlet_face_ids") : json::Value(json::Array{}));
    bcs.set("cfd_outlet_face_ids", parsed_root.find("cfd_outlet_face_ids") ? *parsed_root.find("cfd_outlet_face_ids") : json::Value(json::Array{}));
    doc.set("boundary_conditions", std::move(bcs));

    if (const auto *exp = parsed_root.find("experiment")) {
        doc.set("experiment", *exp);
    }
    doc.set("evidence_records", json::Array{});
    json::Value prefs{json::Object{}};
    prefs.set("explode_factor", read_d(parsed_root, "explode_factor", 0.0));
    if (const auto *lib_pay = parsed_root.find("library_mates_payload")) {
        if (const auto *smg = lib_pay->find("show_mate_gizmos")) prefs.set("show_mate_gizmos", *smg);
        if (const auto *am = lib_pay->find("animate_mates")) prefs.set("animate_mates", *am);
    }
    doc.set("presentation_preferences", std::move(prefs));

    std::string g_err;
    if (!validate_v2_assembly_and_graphs(doc, &g_err)) {
        res.error_category = "invalid_project";
        res.error_message = g_err;
        return res;
    }

    out_v2 = std::move(doc);
    res.migrated_from_version = is_v1 ? "1.0" : (is_legacy_01 ? "0.1" : "native-flat-1.x");
    res.legacy_uuid5_migrated = migrated_v5;
    res.ok = true;
    return res;
}

bool save_project_recovery_snapshot_cpp(
    const std::filesystem::path &workspace_state_dir,
    const std::string &project_id,
    const std::filesystem::path &target_file_hint,
    const std::string &v2_json_text,
    const std::string &doc_sha256,
    const std::string &eng_input_sha256,
    std::string *error_out) {
    if (!is_valid_uuid(project_id)) {
        if (error_out) *error_out = "Invalid project_id UUID for recovery snapshot";
        return false;
    }
    const auto rec_dir = workspace_state_dir / "recovery" / project_id;
    const auto snap_path = rec_dir / "last-valid.v2.json";
    auto w1 = atomic_write_file(snap_path, v2_json_text);
    if (!w1.ok) {
        if (error_out) *error_out = w1.error_message;
        return false;
    }
    json::Value man{json::Object{}};
    man.set("document_version", "2.0");
    man.set("project_id", project_id);
    man.set("project_path", target_file_hint.filename().string());
    man.set("document_sha256", doc_sha256);
    man.set("engineering_input_sha256", eng_input_sha256);
    auto w2 = atomic_write_file(rec_dir / "manifest.v2.json", json::serialize_pretty(man));
    if (!w2.ok) {
        if (error_out) *error_out = w2.error_message;
        return false;
    }
    if (!target_file_hint.empty()) {
        const std::string hint_key = sha256_hex_str(target_file_hint.lexically_normal().generic_string()).substr(0, 24);
        json::Value ptr{json::Object{}};
        ptr.set("project_id", project_id);
        ptr.set("project_file", target_file_hint.filename().string());
        atomic_write_file(workspace_state_dir / "recovery" / "by-target" / (hint_key + ".json"), json::serialize_pretty(ptr));
    }
    return true;
}

bool save_project_version_snapshot_cpp(
    const std::filesystem::path &workspace_state_dir,
    const std::string &project_id,
    const std::string &project_name,
    const std::string &revision_id,
    int document_revision,
    const std::string &v2_json_text,
    const std::string &doc_sha256,
    const std::string &eng_input_sha256,
    const std::string &note,
    DocumentVersionEntry *out_entry,
    std::string *error_out) {
    if (!is_valid_uuid(project_id)) {
        if (error_out) *error_out = "Invalid project_id UUID for version snapshot";
        return false;
    }
    const auto ver_root = workspace_state_dir / "versions" / project_id;
    const auto idx_path = ver_root / "index.v2.json";
    std::vector<DocumentVersionEntry> existing = list_project_versions_cpp(workspace_state_dir, project_id, error_out);
    if (error_out && !error_out->empty()) {
        return false;
    }
    int max_v = 0;
    for (const auto &e : existing) max_v = std::max(max_v, e.version);
    const int next_v = max_v + 1;
    char dir_buf[64]{};
    std::snprintf(dir_buf, sizeof(dir_buf), "v%04d_%s", next_v, doc_sha256.substr(0, 12).c_str());
    const std::string rel_id(dir_buf);
    const auto ver_file = ver_root / rel_id / "project.v2.json";
    auto wf = atomic_write_file(ver_file, v2_json_text);
    if (!wf.ok) {
        if (error_out) *error_out = wf.error_message;
        return false;
    }
    DocumentVersionEntry entry;
    entry.version = next_v;
    entry.id = rel_id;
    entry.project_id = project_id;
    entry.revision_id = revision_id;
    entry.document_revision = document_revision;
    entry.path = (std::filesystem::path("versions") / project_id / rel_id / "project.v2.json").generic_string();
    entry.document_sha256 = doc_sha256;
    entry.engineering_input_sha256 = eng_input_sha256;
    entry.note = note;
    existing.push_back(entry);

    json::Array varr;
    for (const auto &e : existing) {
        json::Value ev{json::Object{}};
        ev.set("version", e.version);
        ev.set("id", e.id);
        ev.set("project_id", e.project_id);
        ev.set("revision_id", e.revision_id);
        ev.set("document_revision", e.document_revision);
        ev.set("path", e.path);
        ev.set("document_sha256", e.document_sha256);
        ev.set("engineering_input_sha256", e.engineering_input_sha256);
        ev.set("note", e.note);
        varr.push_back(std::move(ev));
    }
    json::Value idx{json::Object{}};
    idx.set("project_id", project_id);
    idx.set("project_name", project_name);
    idx.set("versions", std::move(varr));
    auto wi = atomic_write_file(idx_path, json::serialize_pretty(idx));
    if (!wi.ok) {
        if (error_out) *error_out = wi.error_message;
        return false;
    }
    if (out_entry) *out_entry = entry;
    return true;
}

std::vector<DocumentVersionEntry> list_project_versions_cpp(
    const std::filesystem::path &workspace_state_dir,
    const std::string &project_id,
    std::string *error_out) {
    if (error_out) error_out->clear();
    std::vector<DocumentVersionEntry> out;
    const auto idx_path = workspace_state_dir / "versions" / project_id / "index.v2.json";
    std::error_code ec;
    if (!std::filesystem::exists(idx_path, ec)) return out;
    std::ifstream ifs(idx_path);
    if (!ifs.is_open()) {
        if (error_out) *error_out = "Unable to open version index file";
        return out;
    }
    std::string text((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    std::string perr;
    const auto parsed = json::parse(text, &perr);
    if (!parsed.has_value() || !parsed->find("versions") || !parsed->find("versions")->as_array()) {
        if (error_out) *error_out = "Corrupted version index JSON: " + perr;
        return out;
    }
    for (const auto &v : *parsed->find("versions")->as_array()) {
        DocumentVersionEntry e;
        if (v.find("version")) v.find("version")->try_int(e.version);
        if (v.find("document_revision")) v.find("document_revision")->try_int(e.document_revision);
        if (v.find("id")) e.id = v.find("id")->get_string();
        if (v.find("project_id")) e.project_id = v.find("project_id")->get_string();
        if (v.find("revision_id")) e.revision_id = v.find("revision_id")->get_string();
        if (v.find("path")) e.path = v.find("path")->get_string();
        if (v.find("document_sha256")) e.document_sha256 = v.find("document_sha256")->get_string();
        if (v.find("engineering_input_sha256")) e.engineering_input_sha256 = v.find("engineering_input_sha256")->get_string();
        if (v.find("note")) e.note = v.find("note")->get_string();
        out.push_back(std::move(e));
    }
    return out;
}

bool recover_project_snapshot_cpp(
    const std::filesystem::path &workspace_state_dir,
    const std::string &project_id,
    std::string &out_v2_json_text,
    std::string *error_out) {
    if (!is_valid_uuid(project_id)) {
        if (error_out) *error_out = "Invalid project_id UUID";
        return false;
    }
    const auto rec_dir = workspace_state_dir / "recovery" / project_id;
    const auto snap_path = rec_dir / "last-valid.v2.json";
    std::ifstream ifs(snap_path);
    if (!ifs.is_open()) {
        if (error_out) *error_out = "No recovery snapshot found for project " + project_id;
        return false;
    }
    std::string text((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    std::string perr;
    const auto parsed = json::parse(text, &perr);
    if (!parsed.has_value()) {
        if (error_out) *error_out = "Recovery snapshot corrupted: " + perr;
        return false;
    }
    const auto man_path = rec_dir / "manifest.v2.json";
    std::ifstream mfs(man_path);
    if (mfs.is_open()) {
        std::string mtext((std::istreambuf_iterator<char>(mfs)), std::istreambuf_iterator<char>());
        if (const auto mp = json::parse(mtext); mp.has_value()) {
            if (const auto *es = mp->find("document_sha256")) {
                if (json::jcs_sha256_hex(*parsed) != es->get_string()) {
                    if (error_out) *error_out = "Recovery snapshot failed SHA-256 integrity verification";
                    return false;
                }
            }
        }
    }
    out_v2_json_text = std::move(text);
    return true;
}

} // namespace lab
