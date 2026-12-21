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
#include <memory>
#include <mutex>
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
#include <sys/file.h>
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

RigidTransform3D compose_transform_wxyz(const RigidTransform3D &parent_world, const RigidTransform3D &child_local) {
    RigidTransform3D out;
    const auto rotated = quat_rotate_wxyz(parent_world.orientation_wxyz, child_local.position_m);
    for (int i = 0; i < 3; ++i) {
        out.position_m[i] = parent_world.position_m[i] + rotated[i];
    }
    out.orientation_wxyz = quat_multiply_wxyz(parent_world.orientation_wxyz, child_local.orientation_wxyz);
    return out;
}

std::array<double, 3> transform_point_wxyz(const RigidTransform3D &t, const std::array<double, 3> &p_local) {
    const auto r = quat_rotate_wxyz(t.orientation_wxyz, p_local);
    return {t.position_m[0] + r[0], t.position_m[1] + r[1], t.position_m[2] + r[2]};
}

bool same_physical_rotation_wxyz(const std::array<double, 4> &a, const std::array<double, 4> &b, double tol) {
    if (!is_unit_quaternion_wxyz(a, 1e-3) || !is_unit_quaternion_wxyz(b, 1e-3)) {
        return false;
    }
    const double na = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2] + a[3] * a[3]);
    const double nb = std::sqrt(b[0] * b[0] + b[1] * b[1] + b[2] * b[2] + b[3] * b[3]);
    const double dot = (a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]) / (na * nb);
    return std::abs(dot) >= (1.0 - tol);
}

bool compute_assembly_world_transforms(
    const json::Value &doc_v2,
    std::map<std::string, RigidTransform3D> &out_world_poses,
    std::string *error_out) {
    out_world_poses.clear();
    const auto *assem = doc_v2.find("assembly");
    if (!assem || !assem->is_object()) return true;
    const auto *insts = assem->find("instances");
    if (!insts || !insts->as_array()) return true;

    struct InstLocal {
        std::string parent_id;
        RigidTransform3D local;
    };
    std::map<std::string, InstLocal> locals;
    for (const auto &inst : *insts->as_array()) {
        const std::string id = inst.find("instance_id") ? inst.find("instance_id")->get_string() : "";
        if (id.empty()) {
            if (error_out) *error_out = "Assembly instance missing instance_id";
            return false;
        }
        InstLocal il;
        if (const auto *pv = inst.find("parent_instance_id"); pv && pv->is_string()) {
            il.parent_id = pv->get_string();
        }
        if (const auto *pos = inst.find("position_m"); pos && pos->as_array() && pos->as_array()->size() == 3) {
            for (int k = 0; k < 3; ++k) {
                if (!(*pos->as_array())[k].try_double(il.local.position_m[k])) {
                    if (error_out) *error_out = "Non-numeric position_m on instance " + id;
                    return false;
                }
            }
        }
        if (const auto *qv = inst.find("orientation_wxyz"); qv && qv->as_array() && qv->as_array()->size() == 4) {
            for (int k = 0; k < 4; ++k) {
                if (!(*qv->as_array())[k].try_double(il.local.orientation_wxyz[k])) {
                    if (error_out) *error_out = "Non-numeric orientation_wxyz on instance " + id;
                    return false;
                }
            }
            if (!is_unit_quaternion_wxyz(il.local.orientation_wxyz)) {
                if (error_out) *error_out = "Non-unit orientation_wxyz on instance " + id;
                return false;
            }
        }
        locals[id] = il;
    }

    std::set<std::string> visiting;
    std::function<bool(const std::string &)> resolve = [&](const std::string &id) -> bool {
        if (out_world_poses.count(id)) return true;
        if (!visiting.insert(id).second) {
            if (error_out) *error_out = "Cycle detected in assembly instances at " + id;
            return false;
        }
        const auto it = locals.find(id);
        if (it == locals.end()) {
            if (error_out) *error_out = "Missing parent_instance_id " + id;
            return false;
        }
        if (it->second.parent_id.empty()) {
            out_world_poses[id] = it->second.local;
        } else {
            if (!resolve(it->second.parent_id)) return false;
            out_world_poses[id] = compose_transform_wxyz(out_world_poses[it->second.parent_id], it->second.local);
        }
        visiting.erase(id);
        return true;
    };

    for (const auto &[id, _] : locals) {
        if (!resolve(id)) return false;
    }
    return true;
}

#ifdef _WIN32
namespace {
std::wstring to_win32_long_path(const std::filesystem::path &p) {
    std::error_code ec;
    std::filesystem::path abs_p = p.is_absolute() ? p : std::filesystem::absolute(p, ec);
    if (ec || abs_p.empty()) abs_p = p;
    abs_p = abs_p.lexically_normal();
    abs_p.make_preferred();
    std::wstring w = abs_p.wstring();
    if (w.rfind(L"\\\\?\\", 0) == 0) return w;
    if (w.rfind(L"\\\\", 0) == 0) {
        return L"\\\\?\\UNC\\" + w.substr(2);
    }
    if (w.size() >= 2 && w[1] == L':') {
        return L"\\\\?\\" + w;
    }
    return w;
}
} // namespace
#endif

std::filesystem::path to_fs_path(const std::filesystem::path &p) {
#ifdef _WIN32
    const std::wstring lp = to_win32_long_path(p);
    if (lp.size() >= 240) {
        return std::filesystem::path(lp);
    }
    return p;
#else
    return p;
#endif
}

bool create_directories_long_safe(const std::filesystem::path &dir, std::error_code &ec) {
    ec.clear();
    if (dir.empty()) return true;
    std::filesystem::create_directories(to_fs_path(dir), ec);
    if (!ec) return true;
#ifdef _WIN32
    std::filesystem::path cur;
    for (const auto &part : dir) {
        cur /= part;
        const std::wstring w = to_win32_long_path(cur);
        if (cur.empty() || cur == cur.root_name() || cur == cur.root_path()) continue;
        if (!CreateDirectoryW(w.c_str(), nullptr)) {
            const DWORD err = GetLastError();
            if (err != ERROR_ALREADY_EXISTS) {
                ec = std::error_code(static_cast<int>(err), std::system_category());
                return false;
            }
        }
    }
    ec.clear();
    return true;
#else
    return false;
#endif
}

static bool path_exists_long_safe(const std::filesystem::path &p, std::error_code &ec) {
    ec.clear();
#ifdef _WIN32
    const DWORD attrs = GetFileAttributesW(to_win32_long_path(p).c_str());
    return attrs != INVALID_FILE_ATTRIBUTES;
#else
    return std::filesystem::exists(p, ec);
#endif
}

static bool path_is_regular_file_long_safe(const std::filesystem::path &p, std::error_code &ec) {
    ec.clear();
#ifdef _WIN32
    const DWORD attrs = GetFileAttributesW(to_win32_long_path(p).c_str());
    return attrs != INVALID_FILE_ATTRIBUTES && (attrs & FILE_ATTRIBUTE_DIRECTORY) == 0;
#else
    return std::filesystem::is_regular_file(p, ec);
#endif
}

#ifdef _WIN32
static bool win32_remove_recursive_w(const std::wstring &wpath) {
    const DWORD attrs = GetFileAttributesW(wpath.c_str());
    if (attrs == INVALID_FILE_ATTRIBUTES) {
        const DWORD err = GetLastError();
        return err == ERROR_FILE_NOT_FOUND || err == ERROR_PATH_NOT_FOUND;
    }
    if ((attrs & FILE_ATTRIBUTE_READONLY) != 0) {
        SetFileAttributesW(wpath.c_str(), attrs & ~FILE_ATTRIBUTE_READONLY);
    }
    if ((attrs & FILE_ATTRIBUTE_DIRECTORY) == 0) {
        return DeleteFileW(wpath.c_str()) != 0;
    }
    if ((attrs & FILE_ATTRIBUTE_REPARSE_POINT) != 0) {
        return RemoveDirectoryW(wpath.c_str()) != 0;
    }
    WIN32_FIND_DATAW fd{};
    const std::wstring pattern = (!wpath.empty() && wpath.back() == L'\\') ? (wpath + L"*") : (wpath + L"\\*");
    HANDLE hFind = FindFirstFileW(pattern.c_str(), &fd);
    bool ok = true;
    if (hFind != INVALID_HANDLE_VALUE) {
        do {
            const std::wstring name(fd.cFileName);
            if (name == L"." || name == L"..") continue;
            const std::wstring child = (!wpath.empty() && wpath.back() == L'\\') ? (wpath + name) : (wpath + L"\\" + name);
            if (!win32_remove_recursive_w(child)) {
                ok = false;
            }
        } while (FindNextFileW(hFind, &fd));
        FindClose(hFind);
    }
    if (!RemoveDirectoryW(wpath.c_str())) {
        ok = false;
    }
    return ok;
}

static std::vector<std::string> list_subdir_names_long_safe(const std::filesystem::path &dir) {
    std::vector<std::string> names;
    const std::wstring dir_w = to_win32_long_path(dir);
    const std::wstring pattern = (!dir_w.empty() && dir_w.back() == L'\\') ? (dir_w + L"*") : (dir_w + L"\\*");
    WIN32_FIND_DATAW fd{};
    HANDLE hFind = FindFirstFileW(pattern.c_str(), &fd);
    if (hFind == INVALID_HANDLE_VALUE) return names;
    do {
        if ((fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) == 0) continue;
        const std::wstring wname(fd.cFileName);
        if (wname == L"." || wname == L"..") continue;
        names.push_back(std::filesystem::path(wname).string());
    } while (FindNextFileW(hFind, &fd));
    FindClose(hFind);
    return names;
}
#else
static std::vector<std::string> list_subdir_names_long_safe(const std::filesystem::path &dir) {
    std::vector<std::string> names;
    std::error_code ec;
    for (const auto &ent : std::filesystem::directory_iterator(dir, ec)) {
        if (!ent.is_directory()) continue;
        names.push_back(ent.path().filename().string());
    }
    return names;
}
#endif

bool remove_all_long_safe(const std::filesystem::path &target) {
#ifdef _WIN32
    return win32_remove_recursive_w(to_win32_long_path(target));
#else
    std::error_code ec;
    std::filesystem::remove_all(target, ec);
    return !ec;
#endif
}

FileWriteResult atomic_write_file(
    const std::filesystem::path &destination,
    const std::string &content,
    const TransactionalFaultHook *fault_hook) {
    static std::atomic<std::uint64_t> tmp_seq{1};
    std::error_code ec;
    const auto parent = destination.parent_path();
    if (!parent.empty()) {
        create_directories_long_safe(parent, ec);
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
    const auto tmp_name = ".tmp." + std::to_string(pid) + "." + std::to_string(seq);
    const auto tmp_path = (parent.empty() ? std::filesystem::path(".") : parent) / tmp_name;

#ifdef _WIN32
    const std::wstring tmp_w = to_win32_long_path(tmp_path);
    const std::wstring dst_w = to_win32_long_path(destination);
    auto cleanup_tmp = [&]() {
        DeleteFileW(tmp_w.c_str());
    };
#else
    auto cleanup_tmp = [&]() {
        std::error_code rm_ec;
        std::filesystem::remove(tmp_path, rm_ec);
    };
#endif

#ifdef _WIN32
    HANDLE h = CreateFileW(tmp_w.c_str(), GENERIC_WRITE, FILE_SHARE_READ, nullptr, CREATE_NEW, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (h == INVALID_HANDLE_VALUE) {
        return {false, "CreateFileW temp file failed (Win32 error " + std::to_string(GetLastError()) + ")"};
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
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
    bool replaced = false;
    DWORD last_err = 0;
    while (true) {
        const DWORD dst_attr = GetFileAttributesW(dst_w.c_str());
        const bool dst_exists = (dst_attr != INVALID_FILE_ATTRIBUTES);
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
        // ERROR_UNABLE_TO_REMOVE_REPLACED also leaves both original names
        // intact, so a temporary obstruction can be retried without losing
        // the destination or the already flushed replacement.
        if ((last_err == ERROR_SHARING_VIOLATION || last_err == ERROR_ACCESS_DENIED ||
             last_err == ERROR_UNABLE_TO_REMOVE_REPLACED) &&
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
#ifdef _WIN32
        const std::wstring cur_w = to_win32_long_path(cur);
        const std::filesystem::path cur_fs(cur_w);
        if (std::filesystem::is_symlink(cur_fs, ec)) {
            if (error_out) *error_out = "Symlink rejected along asset path: " + cur.string();
            return false;
        }
        const DWORD attrs = GetFileAttributesW(cur_w.c_str());
        if (attrs != INVALID_FILE_ATTRIBUTES && (attrs & FILE_ATTRIBUTE_REPARSE_POINT) != 0) {
            if (error_out) *error_out = "Win32 reparse point / junction rejected along asset path: " + cur.string();
            return false;
        }
#else
        if (std::filesystem::is_symlink(cur, ec)) {
            if (error_out) *error_out = "Symlink rejected along asset path: " + cur.string();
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
#ifdef _WIN32
        const std::filesystem::path full_fs(to_win32_long_path(full));
#else
        const auto &full_fs = full;
#endif
        std::error_code ec;
        if (!path_exists_long_safe(full, ec)) {
            if (error_category_out) *error_category_out = "missing_asset";
            if (error_detail_out) *error_detail_out = "Missing asset: " + rel;
            return false;
        }
        if (!path_is_regular_file_long_safe(full, ec)) {
            if (error_category_out) *error_category_out = "corrupt_asset";
            if (error_detail_out) *error_detail_out = "Asset is not a regular file: " + rel;
            return false;
        }
        std::ifstream ifs(full_fs, std::ios::binary);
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

FileWriteResult stage_document_assets_cpp(
    const json::Value &doc_v2,
    const std::filesystem::path &source_root,
    const std::filesystem::path &destination_root,
    bool verify_only) {
    const auto *geom = doc_v2.find("geometry");
    if (!geom) return {true, ""};
    const auto *assets = geom->find("assets");
    if (!assets) return {true, ""};
    const auto *arr = assets->as_array();
    if (!arr) {
        return {false, "geometry.assets must be an array"};
    }
    if (arr->empty()) return {true, ""};
    if (source_root.empty()) {
        return {false, "Missing source asset root for document with " + std::to_string(arr->size()) + " required geometry assets"};
    }
    std::string err_cat, err_det;
    if (!verify_document_assets_safe(doc_v2, source_root, &err_cat, &err_det)) {
        return {false, err_det};
    }
    if (verify_only || destination_root.empty()) {
        return {true, ""};
    }
    std::error_code ec;
    const auto norm_src = std::filesystem::weakly_canonical(source_root, ec);
    const auto norm_dst = std::filesystem::weakly_canonical(destination_root, ec);
    if (!ec && norm_src == norm_dst) {
        return {true, ""};
    }

    for (const auto &item : *arr) {
        const std::string rel = item.find("path")->get_string();
        const std::string expected_sha = item.find("sha256")->get_string();
        std::string path_err;
        if (!verify_safe_relative_asset_path(destination_root, rel, &path_err)) {
            return {false, "Destination asset path blocked: " + path_err};
        }
        const auto src_file = source_root / std::filesystem::path(rel);
        const auto dst_file = destination_root / std::filesystem::path(rel);
#ifdef _WIN32
        const auto src_file_fs = std::filesystem::path(to_win32_long_path(src_file));
        const auto dst_file_fs = std::filesystem::path(to_win32_long_path(dst_file));
#else
        const auto &src_file_fs = src_file;
        const auto &dst_file_fs = dst_file;
#endif
        std::ifstream ifs(src_file_fs, std::ios::binary);
        if (!ifs.is_open()) {
            return {false, "Cannot open source asset for staging: " + rel};
        }
        std::string bytes((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
        if (sha256_hex_str(bytes) != expected_sha) {
            return {false, "Source asset SHA-256 mismatch during staging: " + rel};
        }
        if (path_exists_long_safe(dst_file, ec)) {
            if (!path_is_regular_file_long_safe(dst_file, ec)) {
                return {false, "Destination asset path exists and is not a regular file: " + rel};
            }
            std::ifstream difs(dst_file_fs, std::ios::binary);
            if (difs.is_open()) {
                std::string dbytes((std::istreambuf_iterator<char>(difs)), std::istreambuf_iterator<char>());
                if (sha256_hex_str(dbytes) == expected_sha) {
                    continue;
                }
            }
        }
        auto wr = atomic_write_file(dst_file, bytes);
        if (!wr.ok) {
            return {false, "Failed to stage asset '" + rel + "': " + wr.error_message};
        }
    }
    return {true, ""};
}

std::filesystem::path resolve_writable_state_dir(
    const std::filesystem::path &preferred_root,
    const std::string &subdir) {
    auto try_writable = [](const std::filesystem::path &dir) -> bool {
        std::error_code ec;
        create_directories_long_safe(dir, ec);
        if (ec) return false;
        // Never truncate an existing file or share a probe between callers.
        const auto probe = to_fs_path(dir / (".write_probe." + generate_uuid_v4() + ".tmp"));
#ifdef _WIN32
        HANDLE h = CreateFileW(probe.c_str(), GENERIC_WRITE | DELETE, 0, nullptr, CREATE_NEW,
                               FILE_ATTRIBUTE_TEMPORARY | FILE_FLAG_DELETE_ON_CLOSE, nullptr);
        if (h == INVALID_HANDLE_VALUE) return false;
        DWORD written = 0;
        const bool good = WriteFile(h, "ok", 2, &written, nullptr) && written == 2;
        return CloseHandle(h) && good;
#else
        const int fd = ::open(probe.c_str(), O_WRONLY | O_CREAT | O_EXCL, 0600);
        if (fd < 0) return false;
        const bool good = ::write(fd, "ok", 2) == 2;
        const bool closed = ::close(fd) == 0;
        return ::unlink(probe.c_str()) == 0 && closed && good;
#endif
    };

#ifdef _WIN32
    if (const wchar_t *env_state = _wgetenv(L"AEROFORGE_STATE_DIR"); env_state && *env_state) {
        const auto explicit_dir = std::filesystem::path(env_state) / subdir;
        if (try_writable(explicit_dir)) return explicit_dir;
    }
#else
    if (const char *env_state = std::getenv("AEROFORGE_STATE_DIR"); env_state && *env_state) {
        const auto explicit_dir = std::filesystem::path(env_state) / subdir;
        if (try_writable(explicit_dir)) return explicit_dir;
    }
#endif

    std::error_code dev_ec;
    const bool is_installed_pkg = !preferred_root.empty() &&
                                  std::filesystem::exists(preferred_root / "package_manifest.json", dev_ec);
    const bool is_dev_checkout = !preferred_root.empty() && !is_installed_pkg &&
                                 std::filesystem::exists(preferred_root / ".git", dev_ec);
    const bool is_isolated_test_root = !preferred_root.empty() && !is_installed_pkg &&
                                       std::filesystem::exists(preferred_root / ".aerolab_test_state_root", dev_ec);
    if (is_dev_checkout || is_isolated_test_root) {
        const auto dev_local = preferred_root / ".local" / subdir;
        if (try_writable(dev_local)) return dev_local;
    }

    std::filesystem::path fallback;
#ifdef _WIN32
    if (const wchar_t *lad = _wgetenv(L"LOCALAPPDATA"); lad && *lad) {
        fallback = std::filesystem::path(lad) / L"AerodynamicsLab" / subdir;
    } else if (const wchar_t *appdata = _wgetenv(L"APPDATA"); appdata && *appdata) {
        fallback = std::filesystem::path(appdata) / L"AerodynamicsLab" / subdir;
    } else
#elif defined(__APPLE__)
    if (const char *home = std::getenv("HOME"); home && *home) {
        if (subdir == "cache" || subdir == "tmp") {
            fallback = std::filesystem::path(home) / "Library" / "Caches" / "AerodynamicsLab" / subdir;
        } else if (subdir == "logs") {
            fallback = std::filesystem::path(home) / "Library" / "Logs" / "AerodynamicsLab";
        } else if (subdir == "config") {
            fallback = std::filesystem::path(home) / "Library" / "Preferences" / "AerodynamicsLab";
        } else {
            fallback = std::filesystem::path(home) / "Library" / "Application Support" / "AerodynamicsLab" / subdir;
        }
    } else
#endif
    if (subdir == "cache" || subdir == "tmp") {
        if (const char *xdg = std::getenv("XDG_CACHE_HOME"); xdg && *xdg) {
            fallback = std::filesystem::path(xdg) / "aerodynamics-lab" / subdir;
        } else if (const char *home = std::getenv("HOME"); home && *home) {
            fallback = std::filesystem::path(home) / ".cache" / "aerodynamics-lab" / subdir;
        }
    } else if (subdir == "config") {
        if (const char *xdg = std::getenv("XDG_CONFIG_HOME"); xdg && *xdg) {
            fallback = std::filesystem::path(xdg) / "aerodynamics-lab";
        } else if (const char *home = std::getenv("HOME"); home && *home) {
            fallback = std::filesystem::path(home) / ".config" / "aerodynamics-lab";
        }
    } else {
        if (const char *xdg = std::getenv("XDG_STATE_HOME"); xdg && *xdg) {
            fallback = std::filesystem::path(xdg) / "aerodynamics-lab" / subdir;
        } else if (const char *home = std::getenv("HOME"); home && *home) {
            fallback = std::filesystem::path(home) / ".local" / "state" / "aerodynamics-lab" / subdir;
        }
    }
    if (!fallback.empty() && try_writable(fallback)) return fallback;

    std::error_code ec;
    const auto temp_dir = std::filesystem::temp_directory_path(ec) / "aerodynamics-lab" / subdir;
    create_directories_long_safe(temp_dir, ec);
    return temp_dir;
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
    auto is_default_workplane = [](const json::Value *wp) -> bool {
        if (!wp || !wp->is_object()) return false;
        const auto *kind = wp->find("kind");
        const auto *pfid = wp->find("picked_face_id");
        const auto *ftid = wp->find("face_topo_id");
        const auto *orig = wp->find("origin_m");
        const auto *nrm = wp->find("normal");
        const auto *uax = wp->find("u_axis");
        const auto *vax = wp->find("v_axis");
        if (!kind || kind->get_string() != "XY") return false;
        std::int64_t fid = 0;
        if (!pfid || !pfid->try_i64(fid) || fid != -1) return false;
        if (!ftid || !ftid->is_string() || !ftid->get_string().empty()) return false;
        auto vec_eq = [](const json::Value *v, std::array<double, 3> exp_v) -> bool {
            if (!v || !v->as_array() || v->as_array()->size() != 3) return false;
            for (int i = 0; i < 3; ++i) {
                double d = 0.0;
                if (!(*v->as_array())[i].try_double(d) || d != exp_v[i]) return false;
            }
            return true;
        };
        return vec_eq(orig, {0.0, 0.0, 0.0}) &&
               vec_eq(nrm, {0.0, 0.0, 1.0}) &&
               vec_eq(uax, {1.0, 0.0, 0.0}) &&
               vec_eq(vax, {0.0, 1.0, 0.0});
    };
    json::Value subset{json::Object{}};
    for (const char *k : kSections) {
        if (const auto *v = doc_v2.find(k)) {
            if (std::string(k) == "part_studio" && v->is_object()) {
                json::Value ps_norm = *v;
                if (const auto *source = ps_norm.find("density_override_source"); source && source->is_null()) {
                    std::erase_if(*std::get_if<json::Object>(&ps_norm.data),
                                  [](const auto &kv) { return kv.first == "density_override_source"; });
                }
                if (is_default_workplane(ps_norm.find("active_workplane"))) {
                    if (auto *obj = std::get_if<json::Object>(&ps_norm.data)) {
                        std::erase_if(*obj, [](const auto &kv) { return kv.first == "active_workplane"; });
                    }
                }
                subset.set(k, std::move(ps_norm));
            } else if (std::string(k) == "discipline_params" && v->is_object()) {
                json::Value dp_norm = *v;
                std::erase_if(*std::get_if<json::Object>(&dp_norm.data), [](const auto &kv) {
                    return kv.second.is_null() && (kv.first == "structural_material_id" ||
                        kv.first == "structural_youngs_modulus_pa" || kv.first == "structural_yield_mpa");
                });
                subset.set(k, std::move(dp_norm));
            } else {
                subset.set(k, *v);
            }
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
    auto is_vec3 = [](const json::Value *v) -> bool {
        if (!v || !v->as_array() || v->as_array()->size() != 3) return false;
        double d = 0.0;
        for (const auto &el : *v->as_array()) {
            if (!el.try_double(d)) return false;
        }
        return true;
    };
    const auto *assem = doc_v2.find("assembly");
    if (assem) {
        if (!assem->is_object()) {
            if (error_out) *error_out = "assembly must be an object";
            return false;
        }
        std::set<std::string> def_ids;
        if (const auto *defs = assem->find("part_definitions")) {
            if (!defs->as_array()) {
                if (error_out) *error_out = "assembly.part_definitions must be an array";
                return false;
            }
            for (const auto &d : *defs->as_array()) {
                if (!d.is_object()) {
                    if (error_out) *error_out = "part_definition entry must be an object";
                    return false;
                }
                const auto *idv = d.find("part_def_id");
                const std::string id = (idv && idv->is_string()) ? idv->get_string() : "";
                if (id.empty() || !def_ids.insert(id).second) {
                    if (error_out) *error_out = "Duplicate or empty part_def_id in assembly";
                    return false;
                }
                auto check_nonneg = [&](const char *k) -> bool {
                    if (const auto *fv = d.find(k)) {
                        double x = 0.0;
                        if (!fv->try_double(x) || x < 0.0) return false;
                    }
                    return true;
                };
                if (!check_nonneg("mass_kg") || !check_nonneg("od_m") || !check_nonneg("id_m") ||
                    !check_nonneg("length_m") || !check_nonneg("width_m") || !check_nonneg("height_m")) {
                    if (error_out) *error_out = "Negative or non-numeric dimension/mass on part_definition " + id;
                    return false;
                }
                if (const auto *bv = d.find("blades")) {
                    int b = 0;
                    if (!bv->try_int(b) || b < 0) {
                        if (error_out) *error_out = "blades must be integer >= 0 on part_definition " + id;
                        return false;
                    }
                }
            }
        }
        std::map<std::string, std::string> inst_parent;
        if (const auto *insts = assem->find("instances")) {
            if (!insts->as_array()) {
                if (error_out) *error_out = "assembly.instances must be an array";
                return false;
            }
            for (const auto &inst : *insts->as_array()) {
                if (!inst.is_object()) {
                    if (error_out) *error_out = "instance entry must be an object";
                    return false;
                }
                const auto *idv = inst.find("instance_id");
                const auto *pidv = inst.find("part_def_id");
                const std::string id = (idv && idv->is_string()) ? idv->get_string() : "";
                const std::string pid = (pidv && pidv->is_string()) ? pidv->get_string() : "";
                if (id.empty() || pid.empty() || def_ids.find(pid) == def_ids.end()) {
                    if (error_out) *error_out = "Assembly instance references missing part_def_id";
                    return false;
                }
                if (inst_parent.count(id)) {
                    if (error_out) *error_out = "Duplicate assembly instance_id: " + id;
                    return false;
                }
                if (const auto *pm = inst.find("position_m"); pm && !is_vec3(pm)) {
                    if (error_out) *error_out = "Invalid position_m vector on instance " + id;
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
                if (pv && !pv->is_null() && !pv->is_string()) {
                    if (error_out) *error_out = "parent_instance_id must be string or null on instance " + id;
                    return false;
                }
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
        std::map<std::string, std::string> body_parent;
        if (const auto *bodies = assem->find("bodies")) {
            if (!bodies->as_array()) {
                if (error_out) *error_out = "assembly.bodies must be an array";
                return false;
            }
            for (const auto &b : *bodies->as_array()) {
                if (!b.is_object()) {
                    if (error_out) *error_out = "body entry must be an object";
                    return false;
                }
                const auto *idv = b.find("id");
                const std::string id = (idv && idv->is_string()) ? idv->get_string() : "";
                if (id.empty() || body_parent.count(id)) {
                    if (error_out) *error_out = "Duplicate or empty rigid body id";
                    return false;
                }
                if (const auto *mv = b.find("mass_kg")) {
                    double m = 0.0;
                    if (!mv->try_double(m) || m < 0.0) {
                        if (error_out) *error_out = "Invalid mass_kg on rigid body " + id;
                        return false;
                    }
                }
                if (const auto *he = b.find("half_extents_m"); he && !is_vec3(he)) {
                    if (error_out) *error_out = "Invalid half_extents_m on rigid body " + id;
                    return false;
                }
                if (const auto *lq = b.find("local_quat_wxyz")) {
                    const auto *qa = lq->as_array();
                    if (!qa || qa->size() != 4) {
                        if (error_out) *error_out = "Invalid local_quat_wxyz on rigid body " + id;
                        return false;
                    }
                    std::array<double, 4> q{};
                    for (int k = 0; k < 4; ++k) {
                        if (!(*qa)[k].try_double(q[k])) {
                            if (error_out) *error_out = "Non-numeric local_quat_wxyz on rigid body " + id;
                            return false;
                        }
                    }
                    if (!is_unit_quaternion_wxyz(q)) {
                        if (error_out) *error_out = "Non-unit local_quat_wxyz on rigid body " + id;
                        return false;
                    }
                }
                const auto *pv = b.find("parent_body_id");
                if (pv && !pv->is_null() && !pv->is_string()) {
                    if (error_out) *error_out = "parent_body_id must be string or null on rigid body " + id;
                    return false;
                }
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
        if (const auto *mates = assem->find("mechanical_mates")) {
            if (!mates->as_array()) {
                if (error_out) *error_out = "assembly.mechanical_mates must be an array";
                return false;
            }
            for (const auto &m : *mates->as_array()) {
                if (!m.is_object()) {
                    if (error_out) *error_out = "mechanical mate must be an object";
                    return false;
                }
                const std::string mid = (m.find("id") && m.find("id")->is_string()) ? m.find("id")->get_string() : "";
                const std::string pb = (m.find("parent_body") && m.find("parent_body")->is_string()) ? m.find("parent_body")->get_string() : "";
                const std::string cb = (m.find("child_body") && m.find("child_body")->is_string()) ? m.find("child_body")->get_string() : "";
                if (mid.empty() || pb.empty() || cb.empty() || pb == cb) {
                    if (error_out) *error_out = "Invalid or self-referential mechanical mate";
                    return false;
                }
                if (!body_parent.empty() && (!body_parent.count(pb) || !body_parent.count(cb))) {
                    if (error_out) *error_out = "Mechanical mate references unknown rigid body";
                    return false;
                }
                if (m.find("anchor_parent_m") && !is_vec3(m.find("anchor_parent_m"))) {
                    if (error_out) *error_out = "Invalid anchor_parent_m on mate " + mid;
                    return false;
                }
                if (m.find("anchor_child_m") && !is_vec3(m.find("anchor_child_m"))) {
                    if (error_out) *error_out = "Invalid anchor_child_m on mate " + mid;
                    return false;
                }
                if (m.find("axis_local") && !is_vec3(m.find("axis_local"))) {
                    if (error_out) *error_out = "Invalid axis_local on mate " + mid;
                    return false;
                }
            }
        }
        if (const auto *elecs = assem->find("electrical_connections")) {
            if (!elecs->as_array()) {
                if (error_out) *error_out = "assembly.electrical_connections must be an array";
                return false;
            }
            for (const auto &ec_v : *elecs->as_array()) {
                if (!ec_v.is_object()) {
                    if (error_out) *error_out = "electrical_connection must be an object";
                    return false;
                }
                const std::string eid = (ec_v.find("id") && ec_v.find("id")->is_string()) ? ec_v.find("id")->get_string() : "";
                const std::string sn = (ec_v.find("source_node") && ec_v.find("source_node")->is_string()) ? ec_v.find("source_node")->get_string() : "";
                const std::string tn = (ec_v.find("target_node") && ec_v.find("target_node")->is_string()) ? ec_v.find("target_node")->get_string() : "";
                if (eid.empty() || sn.empty() || tn.empty()) {
                    if (error_out) *error_out = "electrical_connection requires non-empty id, source_node, and target_node";
                    return false;
                }
                if (const auto *awg = ec_v.find("wire_awg")) {
                    int w = 0;
                    if (!awg->try_int(w) || w < 2 || w > 30) {
                        if (error_out) *error_out = "electrical_connection wire_awg must be int in [2, 30]";
                        return false;
                    }
                }
                if (const auto *lm = ec_v.find("length_m")) {
                    double d = 0.0;
                    if (!lm->try_double(d) || d < 0.0) {
                        if (error_out) *error_out = "electrical_connection length_m must be >= 0";
                        return false;
                    }
                }
            }
        }
    }
    if (const auto *cg = doc_v2.find("control_graph")) {
        if (!cg->is_object()) {
            if (error_out) *error_out = "control_graph must be an object";
            return false;
        }
        if (const auto *nodes = cg->find("nodes")) {
            if (!nodes->as_array()) {
                if (error_out) *error_out = "control_graph.nodes must be an array";
                return false;
            }
            std::set<int> ids;
            for (const auto &n : *nodes->as_array()) {
                if (!n.is_object()) {
                    if (error_out) *error_out = "control_graph node must be an object";
                    return false;
                }
                int nid = -1;
                if (!n.find("id") || !n.find("id")->try_int(nid) || nid < 0 || !ids.insert(nid).second) {
                    if (error_out) *error_out = "Duplicate or invalid control graph node id";
                    return false;
                }
                if (!n.find("block_id") || !n.find("block_id")->is_string() || n.find("block_id")->get_string().empty() ||
                    !n.find("kind") || !n.find("kind")->is_string() || n.find("kind")->get_string().empty()) {
                    if (error_out) *error_out = "control_graph node missing non-empty block_id or kind";
                    return false;
                }
            }
        }
    }
    return true;
}

bool validate_v2_document_strict(
    const json::Value &doc_v2,
    std::string *error_category_out,
    std::string *error_detail_out) {
    auto fail = [&](const char *cat, const std::string &msg) -> bool {
        if (error_category_out) *error_category_out = cat;
        if (error_detail_out) *error_detail_out = msg;
        return false;
    };
    if (!doc_v2.is_object()) {
        return fail("corrupt_document", "Document root must be a JSON object");
    }

    auto check_allowed_keys = [&](const json::Value &obj, const char *ctx, std::initializer_list<const char *> allowed) -> bool {
        const auto *entries = obj.as_object();
        if (!entries) return fail("invalid_project", std::string(ctx) + " must be a JSON object");
        for (const auto &[k, _] : *entries) {
            bool found = false;
            for (const char *a : allowed) {
                if (k == a) { found = true; break; }
            }
            if (!found) {
                return fail("invalid_project", std::string("Unsupported property or extension '") + k + "' in " + ctx);
            }
        }
        return true;
    };

    if (!check_allowed_keys(doc_v2, "root", {
            "schema_id", "document_version", "conventions", "metadata", "classification",
            "vehicle_params", "environment", "powertrain_selection", "discipline_params",
            "part_studio", "assembly", "composite_layup", "boundary_conditions",
            "solver_config", "control_graph", "geometry", "experiment",
            "evidence_records", "presentation_preferences"})) {
        return false;
    }

    const auto *ver = doc_v2.find("document_version");
    if (!ver || !ver->is_string() || ver->get_string() != "2.0") {
        return fail("incompatible_version", "Expected document_version == '2.0'");
    }
    const auto *sid = doc_v2.find("schema_id");
    if (!sid || !sid->is_string() || sid->get_string() != "aeroforge.engineering_document.v2") {
        return fail("invalid_project", "v2.0 document requires schema_id == 'aeroforge.engineering_document.v2'");
    }

    if (const auto *conv = doc_v2.find("conventions")) {
        if (!conv->is_object()) return fail("invalid_project", "conventions must be an object");
        if (!check_allowed_keys(*conv, "conventions", {
                "units", "world_frame", "quaternion_order", "rotation_convention",
                "length_unit", "mass_unit", "time_unit", "angle_unit",
                "temperature_unit", "pressure_unit", "force_unit"})) return false;
        auto req_lit = [&](const char *k, const char *expected) -> bool {
            if (const auto *v = conv->find(k)) {
                if (!v->is_string() || v->get_string() != expected) {
                    return fail("invalid_project", std::string("Unsupported conventions.") + k + ": expected '" + expected + "'");
                }
            }
            return true;
        };
        if (!req_lit("units", "SI") ||
            !req_lit("world_frame", "local_right_handed_z_up") ||
            !req_lit("quaternion_order", "wxyz") ||
            !req_lit("rotation_convention", "active_hamilton") ||
            !req_lit("length_unit", "m") ||
            !req_lit("mass_unit", "kg") ||
            !req_lit("time_unit", "s") ||
            !req_lit("angle_unit", "rad") ||
            !req_lit("temperature_unit", "K") ||
            !req_lit("pressure_unit", "Pa") ||
            !req_lit("force_unit", "N")) {
            return false;
        }
    }

    const auto *meta = doc_v2.find("metadata");
    if (!meta || !meta->is_object()) {
        return fail("invalid_project", "v2.0 document missing metadata object");
    }
    if (!check_allowed_keys(*meta, "metadata", {
            "project_id", "name", "document_revision", "revision_id",
            "parent_revision_id", "forked_from_project_id", "forked_from_revision_id",
            "author", "created_utc", "updated_utc", "migrated_from_version",
            "legacy_uuid5_migrated", "legacy_migrated_items", "unsupported_features"})) return false;

    const std::string pid = (meta->find("project_id") && meta->find("project_id")->is_string()) ? meta->find("project_id")->get_string() : "";
    const std::string rid = (meta->find("revision_id") && meta->find("revision_id")->is_string()) ? meta->find("revision_id")->get_string() : "";
    const std::string name = (meta->find("name") && meta->find("name")->is_string()) ? meta->find("name")->get_string() : "";
    if (!is_valid_uuid(pid) || !is_valid_uuid(rid) || name.empty() || name.size() > 256) {
        return fail("invalid_project", "v2.0 metadata requires valid UUIDv4/UUID project_id, revision_id, and non-empty name");
    }
    if (const auto *dr = meta->find("document_revision")) {
        int drv = 0;
        if (!dr->try_int(drv) || drv < 1) {
            return fail("invalid_project", "metadata.document_revision must be integer >= 1");
        }
    }
    for (const char *opt_uuid : {"parent_revision_id", "forked_from_project_id", "forked_from_revision_id"}) {
        if (const auto *uv = meta->find(opt_uuid); uv && !uv->is_null()) {
            if (!uv->is_string() || !is_valid_uuid(uv->get_string())) {
                return fail("invalid_project", std::string("Invalid UUID in metadata.") + opt_uuid);
            }
        }
    }
    if (const auto *av = meta->find("author")) {
        if (!av->is_string() || av->get_string().empty() || av->get_string().size() > 128) {
            return fail("invalid_project", "metadata.author must be non-empty string");
        }
    }
    if (const auto *lum = meta->find("legacy_uuid5_migrated"); lum && !lum->is_bool()) {
        return fail("invalid_project", "metadata.legacy_uuid5_migrated must be boolean");
    }

    auto chk_num = [&](const json::Value &o, const char *k, const char *ctx, bool strict_pos, bool nonneg) -> bool {
        const auto *v = o.find(k);
        if (!v) return true;
        double d = 0.0;
        if (!v->try_double(d)) return fail("invalid_project", std::string(ctx) + "." + k + " must be finite number");
        if (strict_pos && d <= 0.0) return fail("invalid_project", std::string(ctx) + "." + k + " must be > 0");
        if (nonneg && d < 0.0) return fail("invalid_project", std::string(ctx) + "." + k + " must be >= 0");
        return true;
    };
    auto chk_int = [&](const json::Value &o, const char *k, const char *ctx, int lo, int hi) -> bool {
        const auto *v = o.find(k);
        if (!v) return true;
        int iv = 0;
        if (!v->try_int(iv) || iv < lo || iv > hi) {
            return fail("invalid_project", std::string(ctx) + "." + k + " must be integer in [" + std::to_string(lo) + ", " + std::to_string(hi) + "]");
        }
        return true;
    };
    auto chk_bool = [&](const json::Value &o, const char *k, const char *ctx) -> bool {
        const auto *v = o.find(k);
        if (!v) return true;
        if (!v->is_bool()) return fail("invalid_project", std::string(ctx) + "." + k + " must be boolean");
        return true;
    };
    auto chk_str = [&](const json::Value &o, const char *k, const char *ctx, bool non_empty = false) -> bool {
        const auto *v = o.find(k);
        if (!v) return true;
        if (!v->is_string() || (non_empty && v->get_string().empty())) {
            return fail("invalid_project", std::string(ctx) + "." + k + (non_empty ? " must be non-empty string" : " must be string"));
        }
        return true;
    };

    if (const auto *cls = doc_v2.find("classification")) {
        if (!cls->is_object()) return fail("invalid_project", "classification must be an object");
        if (!check_allowed_keys(*cls, "classification", {
                "vehicle_family", "design_template", "benchmark_preset", "native_family_enum"})) return false;
        static constexpr const char *kValidFamilies[] = {
            "multirotor", "fixed_wing", "helicopter", "vtol", "seaplane", "jet",
            "insect_flapper", "morphing_wing", "cargo_uav", "tailsitter",
            "flying_wing", "rocket_spacecraft", "airliner", "human_scale", "component_part"
        };
        if (const auto *vf = cls->find("vehicle_family")) {
            if (!vf->is_string()) return fail("invalid_project", "classification.vehicle_family must be string");
            bool known = false;
            for (const char *kf : kValidFamilies) {
                if (vf->get_string() == kf) { known = true; break; }
            }
            if (!known) {
                return fail("invalid_project", "Unsupported classification.vehicle_family '" + vf->get_string() + "'");
            }
        }
        if (const auto *dt = cls->find("design_template"); dt && !dt->is_null() && !dt->is_string()) {
            return fail("invalid_project", "classification.design_template must be string or null");
        }
        if (const auto *bp = cls->find("benchmark_preset"); bp && !bp->is_null() && !bp->is_string()) {
            return fail("invalid_project", "classification.benchmark_preset must be string or null");
        }
        if (!chk_int(*cls, "native_family_enum", "classification", 0, 16)) return false;
    }

    if (const auto *vp = doc_v2.find("vehicle_params")) {
        if (!vp->is_object()) return fail("invalid_project", "vehicle_params must be an object");
        if (!check_allowed_keys(*vp, "vehicle_params", {
                "rotor_count", "arm_length_m", "frame_width_m", "hub_height_m", "prop_diameter_m",
                "prop_pitch_rad", "prop_blades", "vtol_tilt_rad", "wingspan_m", "root_chord_m",
                "tip_chord_m", "sweep_rad", "dihedral_rad", "twist_tip_rad", "airfoil_code",
                "fuselage_length_m", "fuselage_radius_m", "main_rotor_diameter_m", "tail_boom_length_m",
                "frame_mass_kg", "motor_mass_kg", "battery_mass_kg", "payload_mass_kg", "fuel_mass_kg",
                "cargo_mass_kg", "pilot_mass_kg", "battery_capacity_ah", "battery_r0_ohm", "battery_cells_s",
                "rotor_rpm", "alpha_rad", "airspeed_m_s", "wing_tc_ratio", "screw_size_idx",
                "titanium_screws", "wire_awg"})) return false;
        if (!chk_int(*vp, "rotor_count", "vehicle_params", 1, 32) ||
            !chk_num(*vp, "arm_length_m", "vehicle_params", true, false) ||
            !chk_num(*vp, "frame_width_m", "vehicle_params", true, false) ||
            !chk_num(*vp, "hub_height_m", "vehicle_params", true, false) ||
            !chk_num(*vp, "prop_diameter_m", "vehicle_params", true, false) ||
            !chk_num(*vp, "prop_pitch_rad", "vehicle_params", false, false) ||
            !chk_int(*vp, "prop_blades", "vehicle_params", 1, 12) ||
            !chk_num(*vp, "vtol_tilt_rad", "vehicle_params", false, false) ||
            !chk_num(*vp, "wingspan_m", "vehicle_params", true, false) ||
            !chk_num(*vp, "root_chord_m", "vehicle_params", true, false) ||
            !chk_num(*vp, "tip_chord_m", "vehicle_params", true, false) ||
            !chk_num(*vp, "sweep_rad", "vehicle_params", false, false) ||
            !chk_num(*vp, "dihedral_rad", "vehicle_params", false, false) ||
            !chk_num(*vp, "twist_tip_rad", "vehicle_params", false, false) ||
            !chk_str(*vp, "airfoil_code", "vehicle_params", true) ||
            !chk_num(*vp, "fuselage_length_m", "vehicle_params", true, false) ||
            !chk_num(*vp, "fuselage_radius_m", "vehicle_params", true, false) ||
            !chk_num(*vp, "main_rotor_diameter_m", "vehicle_params", true, false) ||
            !chk_num(*vp, "tail_boom_length_m", "vehicle_params", true, false) ||
            !chk_num(*vp, "frame_mass_kg", "vehicle_params", true, false) ||
            !chk_num(*vp, "motor_mass_kg", "vehicle_params", true, false) ||
            !chk_num(*vp, "battery_mass_kg", "vehicle_params", false, true) ||
            !chk_num(*vp, "payload_mass_kg", "vehicle_params", false, true) ||
            !chk_num(*vp, "fuel_mass_kg", "vehicle_params", false, true) ||
            !chk_num(*vp, "cargo_mass_kg", "vehicle_params", false, true) ||
            !chk_num(*vp, "pilot_mass_kg", "vehicle_params", false, true) ||
            !chk_num(*vp, "battery_capacity_ah", "vehicle_params", true, false) ||
            !chk_num(*vp, "battery_r0_ohm", "vehicle_params", true, false) ||
            !chk_int(*vp, "battery_cells_s", "vehicle_params", 1, 24) ||
            !chk_num(*vp, "rotor_rpm", "vehicle_params", false, true) ||
            !chk_num(*vp, "alpha_rad", "vehicle_params", false, false) ||
            !chk_num(*vp, "airspeed_m_s", "vehicle_params", false, true) ||
            !chk_int(*vp, "screw_size_idx", "vehicle_params", 0, 5) ||
            !chk_bool(*vp, "titanium_screws", "vehicle_params") ||
            !chk_int(*vp, "wire_awg", "vehicle_params", 2, 30)) {
            return false;
        }
        if (const auto *tc = vp->find("wing_tc_ratio")) {
            double d = 0.0;
            if (!tc->try_double(d) || d <= 0.0 || d >= 1.0) {
                return fail("invalid_project", "vehicle_params.wing_tc_ratio must be in (0, 1)");
            }
        }
    }

    if (const auto *env = doc_v2.find("environment")) {
        if (!env->is_object()) return fail("invalid_project", "environment must be an object");
        if (!check_allowed_keys(*env, "environment", {
                "world_frame", "ambient_temperature_k", "pressure_pa", "altitude_asl_m",
                "rain_mm_h", "relative_humidity", "snow_water_equivalent_mm_h",
                "icing_requested", "wind_world_m_s", "turbulence_pct", "terrain_asset_id"})) return false;
        if (const auto *wf = env->find("world_frame")) {
            if (!wf->is_string() || wf->get_string() != "local_right_handed_z_up") {
                return fail("invalid_project", "Unsupported environment.world_frame (expected local_right_handed_z_up)");
            }
        }
        if (!chk_num(*env, "ambient_temperature_k", "environment", true, false) ||
            !chk_num(*env, "pressure_pa", "environment", true, false) ||
            !chk_num(*env, "altitude_asl_m", "environment", false, false) ||
            !chk_num(*env, "rain_mm_h", "environment", false, true) ||
            !chk_num(*env, "snow_water_equivalent_mm_h", "environment", false, true) ||
            !chk_bool(*env, "icing_requested", "environment")) {
            return false;
        }
        if (const auto *rh = env->find("relative_humidity")) {
            double d = 0.0;
            if (!rh->try_double(d) || d < 0.0 || d > 1.0) return fail("invalid_project", "environment.relative_humidity must be in [0, 1]");
        }
        if (const auto *tp = env->find("turbulence_pct")) {
            double d = 0.0;
            if (!tp->try_double(d) || d < 0.0 || d > 100.0) return fail("invalid_project", "environment.turbulence_pct must be in [0, 100]");
        }
        if (const auto *wv = env->find("wind_world_m_s")) {
            if (!wv->as_array() || wv->as_array()->size() != 3) {
                return fail("invalid_project", "environment.wind_world_m_s must be 3-element numeric vector");
            }
            double tmp = 0.0;
            for (const auto &c : *wv->as_array()) {
                if (!c.try_double(tmp)) return fail("invalid_project", "environment.wind_world_m_s contains non-numeric entry");
            }
        }
        if (const auto *ta = env->find("terrain_asset_id"); ta && !ta->is_null() && !ta->is_string()) {
            return fail("invalid_project", "environment.terrain_asset_id must be string or null");
        }
    }

    if (const auto *pws = doc_v2.find("powertrain_selection")) {
        if (!pws->is_object()) return fail("invalid_project", "powertrain_selection must be an object");
        if (!check_allowed_keys(*pws, "powertrain_selection", {
                "hardware_catalog_idx", "active_propulsion_part_id", "active_battery_part_id",
                "motor_cooling_grade", "alt_prop_mode", "toroidal_prop_enabled", "use_bench_calibration",
                "cal_measured_mass_kg", "cal_measured_max_thrust_n", "cal_measured_r0_ohm", "cal_measured_hover_a"})) return false;
        if (!chk_int(*pws, "hardware_catalog_idx", "powertrain_selection", 0, 32) ||
            !chk_str(*pws, "active_propulsion_part_id", "powertrain_selection") ||
            !chk_str(*pws, "active_battery_part_id", "powertrain_selection") ||
            !chk_int(*pws, "motor_cooling_grade", "powertrain_selection", 0, 2) ||
            !chk_int(*pws, "alt_prop_mode", "powertrain_selection", 0, 4) ||
            !chk_bool(*pws, "toroidal_prop_enabled", "powertrain_selection") ||
            !chk_bool(*pws, "use_bench_calibration", "powertrain_selection") ||
            !chk_num(*pws, "cal_measured_mass_kg", "powertrain_selection", false, true) ||
            !chk_num(*pws, "cal_measured_max_thrust_n", "powertrain_selection", false, true) ||
            !chk_num(*pws, "cal_measured_r0_ohm", "powertrain_selection", false, true) ||
            !chk_num(*pws, "cal_measured_hover_a", "powertrain_selection", false, true)) {
            return false;
        }
    }

    if (const auto *dp = doc_v2.find("discipline_params")) {
        if (!dp->is_object()) return fail("invalid_project", "discipline_params must be an object");
        if (!chk_int(*dp, "redundant_fcc_channels", "discipline_params", 1, 8)) return false;
        for (const auto &[k, v] : *dp->as_object()) {
            if (k == "payload_released" || k == "stealth_shaping" || k == "vortex_generators" ||
                k == "use_stealth_ram" || k == "jet_afterburner" || k == "jet_ramjet" ||
                k == "rocket_saturn_v_preset" || k == "afc_enabled" || k == "afc_backup_flaps_locked") {
                if (!v.is_bool()) return fail("invalid_project", "discipline_params." + k + " must be bool");
            } else if (k == "redundant_fcc_channels" || k == "afc_slots" || k == "inventor_preset_idx" || k == "human_scale_mode") {
                int iv = 0;
                if (!v.try_int(iv)) return fail("invalid_project", "discipline_params." + k + " must be int");
            } else if (k == "structural_material_id") {
                if (!v.is_null() && (!v.is_string() || v.get_string().empty())) {
                    return fail("invalid_project", "discipline_params.structural_material_id must be a non-empty string");
                }
            } else if (k == "structural_youngs_modulus_pa" || k == "structural_yield_mpa") {
                double d = 0.0;
                if (!v.is_null() && (!v.try_double(d) || d <= 0.0)) {
                    return fail("invalid_project", "discipline_params." + k + " must be finite and > 0");
                }
            } else {
                double d = 0.0;
                if (!v.try_double(d)) return fail("invalid_project", "discipline_params." + k + " must be numeric");
            }
        }
    }

    if (const auto *ps = doc_v2.find("part_studio")) {
        if (!ps->is_object()) return fail("invalid_project", "part_studio must be an object");
        if (!check_allowed_keys(*ps, "part_studio", {
                "part_name", "sketch_kind", "width_m", "length_m", "thickness_m", "hole_radius_m",
                "revolve_360", "circular_pattern_count", "material_name", "density_kg_m3", "density_override_source",
                "freeform_mode", "picked_face_id", "active_workplane", "freeform_sketch",
                "freeform_features", "attach_custom_part"})) return false;
        if (const auto *source = ps->find("density_override_source"); source && !source->is_null()) {
            if (!source->is_string() || source->get_string().empty() || !ps->find("density_kg_m3")) {
                return fail("invalid_project", "Invalid part_studio density override");
            }
        }
        if (!chk_num(*ps, "width_m", "part_studio", true, false) ||
            !chk_num(*ps, "length_m", "part_studio", true, false) ||
            !chk_num(*ps, "thickness_m", "part_studio", true, false) ||
            !chk_num(*ps, "hole_radius_m", "part_studio", false, true) ||
            !chk_int(*ps, "circular_pattern_count", "part_studio", 1, 64) ||
            !chk_num(*ps, "density_kg_m3", "part_studio", true, false)) {
            return false;
        }
    }

    if (const auto *cl = doc_v2.find("composite_layup")) {
        if (!cl->is_object()) return fail("invalid_project", "composite_layup must be an object");
        if (!check_allowed_keys(*cl, "composite_layup", {"plies"})) return false;
        if (const auto *pa = cl->find("plies")) {
            if (!pa->as_array()) return fail("invalid_project", "composite_layup.plies must be an array");
            for (const auto &ply : *pa->as_array()) {
                if (!ply.is_object()) return fail("invalid_project", "composite ply must be an object");
                if (!check_allowed_keys(ply, "composite_ply", {"material", "angle_rad", "thickness_m"})) return false;
                if (!chk_str(ply, "material", "composite_ply") ||
                    !chk_num(ply, "angle_rad", "composite_ply", false, false) ||
                    !chk_num(ply, "thickness_m", "composite_ply", true, false)) return false;
            }
        }
    }

    if (const auto *bcs = doc_v2.find("boundary_conditions")) {
        if (!bcs->is_object()) return fail("invalid_project", "boundary_conditions must be an object");
        if (!check_allowed_keys(*bcs, "boundary_conditions", {
                "conformal_mesh_tier", "fea_fixed_face_ids", "fea_loaded_face_ids",
                "cfd_inlet_face_ids", "cfd_outlet_face_ids"})) return false;
        if (!chk_int(*bcs, "conformal_mesh_tier", "boundary_conditions", 0, 2)) return false;
        for (const char *fk : {"fea_fixed_face_ids", "fea_loaded_face_ids", "cfd_inlet_face_ids", "cfd_outlet_face_ids"}) {
            if (const auto *fa = bcs->find(fk)) {
                if (!fa->as_array()) return fail("invalid_project", std::string("boundary_conditions.") + fk + " must be array");
                for (const auto &item : *fa->as_array()) {
                    int id = -1;
                    if (!item.try_int(id) || id < 0) {
                        return fail("invalid_project", std::string("boundary_conditions.") + fk + " values must be int >= 0");
                    }
                }
            }
        }
    }

    if (const auto *sc = doc_v2.find("solver_config")) {
        if (!sc->is_object()) return fail("invalid_project", "solver_config must be an object");
        if (!check_allowed_keys(*sc, "solver_config", {
                "viscous_cfd_closure", "viscous_cfd_res", "viscous_cfd_max_iters",
                "viscous_cfd_cont_tol", "viscous_cfd_mom_tol", "wall_heat_flux_w_m2",
                "cfd_turbulence_intensity_pct", "cfd_wall_roughness_m", "cfd_outlet_gauge_pa",
                "cfd_include_rotors", "nonlinear_fea_mode", "fea_load_factor_g",
                "bird_velocity_m_s", "bird_mass_kg"})) return false;
        if (!chk_int(*sc, "viscous_cfd_closure", "solver_config", 0, 3) ||
            !chk_int(*sc, "viscous_cfd_res", "solver_config", 0, 2) ||
            !chk_int(*sc, "viscous_cfd_max_iters", "solver_config", 1, 100000) ||
            !chk_num(*sc, "viscous_cfd_cont_tol", "solver_config", true, false) ||
            !chk_num(*sc, "viscous_cfd_mom_tol", "solver_config", true, false) ||
            !chk_num(*sc, "wall_heat_flux_w_m2", "solver_config", false, false) ||
            !chk_num(*sc, "cfd_turbulence_intensity_pct", "solver_config", false, true) ||
            !chk_num(*sc, "cfd_wall_roughness_m", "solver_config", false, true) ||
            !chk_num(*sc, "cfd_outlet_gauge_pa", "solver_config", false, false) ||
            !chk_bool(*sc, "cfd_include_rotors", "solver_config") ||
            !chk_int(*sc, "nonlinear_fea_mode", "solver_config", 0, 3) ||
            !chk_num(*sc, "fea_load_factor_g", "solver_config", false, false) ||
            !chk_num(*sc, "bird_velocity_m_s", "solver_config", false, true) ||
            !chk_num(*sc, "bird_mass_kg", "solver_config", false, true)) {
            return false;
        }
    }

    if (const auto *geom = doc_v2.find("geometry")) {
        if (!geom->is_object()) return fail("invalid_project", "geometry must be an object");
        if (!check_allowed_keys(*geom, "geometry", {"assets", "legacy_parts", "legacy_rotors"})) return false;
        if (const auto *assets = geom->find("assets")) {
            if (!assets->as_array()) return fail("invalid_project", "geometry.assets must be an array");
            std::set<std::string> seen_ids;
            for (const auto &a : *assets->as_array()) {
                if (!a.is_object()) return fail("invalid_project", "geometry.asset entry must be object");
                if (!check_allowed_keys(a, "geometry.asset", {"id", "path", "sha256", "role"})) return false;
                const auto *aid = a.find("id");
                const auto *ap = a.find("path");
                const auto *as = a.find("sha256");
                const auto *ar = a.find("role");
                if (!aid || !aid->is_string() || aid->get_string().empty() ||
                    !ap || !ap->is_string() || ap->get_string().empty() ||
                    !as || !as->is_string() || as->get_string().size() != 64 ||
                    !ar || !ar->is_string()) {
                    return fail("invalid_project", "geometry.asset requires valid id, path, 64-hex sha256, and role");
                }
                if (!seen_ids.insert(aid->get_string()).second) {
                    return fail("invalid_project", "Duplicate geometry asset id: " + aid->get_string());
                }
                for (unsigned char c : as->get_string()) {
                    if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) {
                        return fail("invalid_project", "geometry.asset sha256 must be lowercase hex");
                    }
                }
                const std::string &rstr = ar->get_string();
                if (rstr != "exact_geometry" && rstr != "display_mesh" && rstr != "drawing" && rstr != "parametric_source") {
                    return fail("invalid_project", "Invalid geometry.asset role: " + rstr);
                }
            }
        }
    }

    if (const auto *exp = doc_v2.find("experiment")) {
        if (!exp->is_object()) return fail("invalid_project", "experiment must be an object");
        if (!check_allowed_keys(*exp, "experiment", {"scenario", "backend_id", "seed", "parameters"})) return false;
        if (!chk_str(*exp, "scenario", "experiment", true) || !chk_str(*exp, "backend_id", "experiment", true)) return false;
        if (const auto *sd = exp->find("seed")) {
            std::int64_t s = -1;
            if (!sd->try_i64(s) || s < 0) return fail("invalid_project", "experiment.seed must be >= 0");
        }
        if (const auto *pr = exp->find("parameters"); pr && !pr->is_object()) {
            return fail("invalid_project", "experiment.parameters must be an object");
        }
    }

    if (const auto *evs = doc_v2.find("evidence_records")) {
        if (!evs->as_array()) return fail("invalid_project", "evidence_records must be an array");
        for (const auto &ev : *evs->as_array()) {
            if (!ev.is_object()) return fail("invalid_project", "evidence_record must be an object");
            if (!check_allowed_keys(ev, "evidence_record", {
                    "evidence_id", "status", "qualification_state", "solver_id",
                    "document_revision", "revision_id", "engineering_input_sha256",
                    "summary", "metrics", "artifacts"})) return false;
            if (const auto *st = ev.find("status")) {
                if (!st->is_string() ||
                    (st->get_string() != "CURRENT" && st->get_string() != "STALE" &&
                     st->get_string() != "FAILED" && st->get_string() != "INCONCLUSIVE")) {
                    return fail("invalid_project", "Invalid evidence_record.status");
                }
            }
            if (const auto *qs = ev.find("qualification_state")) {
                if (!qs->is_string() ||
                    (qs->get_string() != "DEVELOPMENT" && qs->get_string() != "QUALIFIED" &&
                     qs->get_string() != "SYNTHETIC" && qs->get_string() != "UNVERIFIED")) {
                    return fail("invalid_project", "Invalid evidence_record.qualification_state");
                }
            }
            if (const auto *dr = ev.find("document_revision")) {
                int dv = 0;
                if (!dr->try_int(dv) || dv < 1) return fail("invalid_project", "evidence_record.document_revision must be >= 1");
            }
            if (const auto *mt = ev.find("metrics"); mt && !mt->is_object()) {
                return fail("invalid_project", "evidence_record.metrics must be an object");
            }
            if (const auto *ar = ev.find("artifacts")) {
                if (!ar->as_array()) return fail("invalid_project", "evidence_record.artifacts must be an array");
                for (const auto &a : *ar->as_array()) {
                    if (!a.is_string()) return fail("invalid_project", "evidence_record.artifacts items must be strings");
                }
            }
        }
    }

    if (const auto *prefs = doc_v2.find("presentation_preferences")) {
        if (!prefs->is_object()) return fail("invalid_project", "presentation_preferences must be an object");
        if (const auto *us = prefs->find("unit_system")) {
            if (!us->is_string() || (us->get_string() != "MetricSI" && us->get_string() != "AviationImperial")) {
                return fail("invalid_project", "Invalid presentation_preferences.unit_system");
            }
        }
        if (const auto *np = prefs->find("nav_preset")) {
            const std::string s = np->is_string() ? np->get_string() : "";
            if (s != "Standard" && s != "Fusion360" && s != "SolidWorks" && s != "Blender" && s != "SiemensNX") {
                return fail("invalid_project", "Invalid presentation_preferences.nav_preset");
            }
        }
    }

    std::string g_err;
    if (!validate_v2_assembly_and_graphs(doc_v2, &g_err)) {
        return fail("invalid_project", g_err);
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
        std::string cat, msg;
        if (!validate_v2_document_strict(parsed_root, &cat, &msg)) {
            res.error_category = cat;
            res.error_message = msg;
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

    // Geometry assets + legacy parts/rotors (if v1 or v0.1)
    json::Value geom{json::Object{}};
    if (const auto *assets = parsed_root.find("assets")) geom.set("assets", *assets);
    else geom.set("assets", json::Array{});
    if (is_v1 && parsed_root.find("vehicle") && parsed_root.find("vehicle")->find("snapshot")) {
        const auto *snap = parsed_root.find("vehicle")->find("snapshot");
        geom.set("legacy_parts", snap->find("parts") ? *snap->find("parts") : json::Value(json::Array{}));
        geom.set("legacy_rotors", snap->find("rotors") ? *snap->find("rotors") : json::Value(json::Array{}));
    } else if (is_legacy_01) {
        geom.set("legacy_parts", parsed_root.find("parts") ? *parsed_root.find("parts") : json::Value(json::Array{}));
        geom.set("legacy_rotors", parsed_root.find("rotors") ? *parsed_root.find("rotors") : json::Value(json::Array{}));
    } else {
        geom.set("legacy_parts", json::Array{});
        geom.set("legacy_rotors", json::Array{});
    }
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
                    pd.set("category", "AssemblyComponent");
                    if (const auto *ga = nd.find("geometry_asset_id"); ga && ga->is_string()) {
                        pd.set("geometry_asset_id", *ga);
                    } else {
                        pd.set("geometry_asset_id", nullptr);
                    }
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

struct ScopedProjectLock::Impl {
    std::shared_ptr<std::mutex> proc_mu;
    std::unique_lock<std::mutex> thread_guard;
#ifdef _WIN32
    HANDLE handle = INVALID_HANDLE_VALUE;
#else
    int fd = -1;
#endif
};

namespace {
std::shared_ptr<std::mutex> get_process_lock_mutex(const std::filesystem::path &lock_file_path) {
    static std::mutex reg_mu;
    static std::map<std::string, std::weak_ptr<std::mutex>> reg;
    std::error_code ec;
    const auto abs_p = std::filesystem::weakly_canonical(lock_file_path, ec);
    const std::string key = ec ? lock_file_path.generic_string() : abs_p.generic_string();
    std::lock_guard<std::mutex> lg(reg_mu);
    auto sp = reg[key].lock();
    if (!sp) {
        sp = std::make_shared<std::mutex>();
        reg[key] = sp;
    }
    return sp;
}
} // namespace

ScopedProjectLock::ScopedProjectLock(const std::filesystem::path &lock_file_path, std::string *error_out)
    : impl_(new Impl()) {
    std::error_code ec;
    const auto parent = lock_file_path.parent_path();
    if (!parent.empty()) {
        create_directories_long_safe(parent, ec);
        if (ec) {
            error_ = "Failed to create lock directory: " + ec.message();
            if (error_out) *error_out = error_;
            return;
        }
    }
    impl_->proc_mu = get_process_lock_mutex(lock_file_path);
    impl_->thread_guard = std::unique_lock<std::mutex>(*impl_->proc_mu);
#ifdef _WIN32
    HANDLE h = CreateFileW(
        to_win32_long_path(lock_file_path).c_str(),
        GENERIC_READ | GENERIC_WRITE,
        FILE_SHARE_READ | FILE_SHARE_WRITE,
        nullptr,
        OPEN_ALWAYS,
        FILE_ATTRIBUTE_NORMAL,
        nullptr);
    if (h == INVALID_HANDLE_VALUE) {
        error_ = "Failed to open project writer lock file";
        if (error_out) *error_out = error_;
        impl_->thread_guard.unlock();
        return;
    }
    OVERLAPPED ov{};
    if (!LockFileEx(h, LOCKFILE_EXCLUSIVE_LOCK, 0, 1, 0, &ov)) {
        CloseHandle(h);
        error_ = "LockFileEx failed on project writer lock";
        if (error_out) *error_out = error_;
        impl_->thread_guard.unlock();
        return;
    }
    impl_->handle = h;
#else
    const int fd = ::open(lock_file_path.c_str(), O_CREAT | O_RDWR, 0644);
    if (fd < 0) {
        error_ = "Failed to open project writer lock file";
        if (error_out) *error_out = error_;
        impl_->thread_guard.unlock();
        return;
    }
    if (::flock(fd, LOCK_EX) != 0) {
        ::close(fd);
        error_ = "flock LOCK_EX failed on project writer lock";
        if (error_out) *error_out = error_;
        impl_->thread_guard.unlock();
        return;
    }
    impl_->fd = fd;
#endif
    locked_ = true;
}

ScopedProjectLock::~ScopedProjectLock() {
    if (!impl_) return;
#ifdef _WIN32
    if (impl_->handle != INVALID_HANDLE_VALUE) {
        OVERLAPPED ov{};
        UnlockFileEx(impl_->handle, 0, 1, 0, &ov);
        CloseHandle(impl_->handle);
        impl_->handle = INVALID_HANDLE_VALUE;
    }
#else
    if (impl_->fd >= 0) {
        ::flock(impl_->fd, LOCK_UN);
        ::close(impl_->fd);
        impl_->fd = -1;
    }
#endif
    if (impl_->thread_guard.owns_lock()) {
        impl_->thread_guard.unlock();
    }
    delete impl_;
    impl_ = nullptr;
}

namespace {
bool read_committed_pointer_info(
    const std::filesystem::path &rec_dir,
    const std::string &project_id,
    bool &out_exists,
    std::uint64_t &out_cur_gen,
    std::string &out_cur_session,
    std::string *error_out) {
    out_exists = false;
    out_cur_gen = 0;
    out_cur_session.clear();
    std::error_code ec;
    const auto committed_raw = rec_dir / "committed.v2.json";
    const auto committed_path = to_fs_path(committed_raw);
    if (!path_exists_long_safe(committed_raw, ec)) {
        return true;
    }
    out_exists = true;
    std::ifstream cfs(committed_path, std::ios::binary);
    if (!cfs.is_open()) {
        if (error_out) *error_out = "Cannot open committed recovery pointer";
        return false;
    }
    std::string ctxt((std::istreambuf_iterator<char>(cfs)), std::istreambuf_iterator<char>());
    std::string perr;
    const auto cp = json::parse(ctxt, &perr);
    if (!cp.has_value() || !cp->is_object()) {
        if (error_out) *error_out = "Corrupt committed recovery pointer JSON: " + perr;
        return false;
    }
    if (const auto *pid_v = cp->find("project_id"); !pid_v || !pid_v->is_string() || pid_v->get_string() != project_id) {
        if (error_out) *error_out = "Committed recovery pointer project_id mismatch";
        return false;
    }
    std::int64_t g = -1;
    if (!cp->find("generation") || !cp->find("generation")->try_i64(g) || g < 0) {
        if (error_out) *error_out = "Committed recovery pointer missing valid generation";
        return false;
    }
    out_cur_gen = static_cast<std::uint64_t>(g);
    if (cp->find("session_id") && cp->find("session_id")->is_string()) {
        out_cur_session = cp->find("session_id")->get_string();
    }
    return true;
}
} // namespace

bool check_project_write_conflict_cpp(
    const std::filesystem::path &workspace_state_dir,
    const std::string &project_id,
    const std::string &session_id,
    std::uint64_t expected_base_generation,
    bool enforce_conflict_check,
    const std::filesystem::path &target_file_path,
    const std::string &expected_target_file_path,
    const std::string &expected_target_jcs_sha256,
    std::string *error_out) {
    if (!enforce_conflict_check) return true;
    if (is_valid_uuid(project_id) && !workspace_state_dir.empty()) {
        const auto rec_dir_raw = workspace_state_dir / "recovery" / project_id;
        std::error_code ec;
        if (path_exists_long_safe(rec_dir_raw, ec)) {
            bool has_ptr = false;
            std::uint64_t cur_gen = 0;
            std::string cur_session;
            std::string ptr_err;
            if (!read_committed_pointer_info(rec_dir_raw, project_id, has_ptr, cur_gen, cur_session, &ptr_err)) {
                if (error_out) *error_out = ptr_err;
                return false;
            }
            if (has_ptr && cur_gen != expected_base_generation) {
                if (error_out) {
                    *error_out = "Stale-session conflict on project " + project_id +
                                 ": committed generation " + std::to_string(cur_gen) +
                                 " (session " + (cur_session.empty() ? "<none>" : cur_session.substr(0, 8)) +
                                 ") != session base generation " + std::to_string(expected_base_generation);
                }
                return false;
            }
        }
    }

    if (!target_file_path.empty() && !expected_target_file_path.empty() && !expected_target_jcs_sha256.empty()) {
        auto conflict = [&](const char *detail) {
            if (error_out) {
                *error_out = "Stale-session primary file conflict on " + target_file_path.filename().string() +
                             ": " + detail;
            }
            return false;
        };
        std::error_code ec;
        const auto target = to_fs_path(target_file_path);
        const auto expected = to_fs_path(std::filesystem::path(expected_target_file_path));
        const auto canonical_target = std::filesystem::weakly_canonical(target, ec);
        if (ec) return conflict("cannot resolve the requested path");
        const auto canonical_expected = std::filesystem::weakly_canonical(expected, ec);
        if (ec) return conflict("cannot resolve the previously loaded path");
        bool same_target = canonical_target == canonical_expected;
        if (!same_target) {
            // Also recognize aliases, including Windows paths with different case.
            const bool target_exists = std::filesystem::exists(target, ec);
            if (ec) return conflict("cannot inspect the requested path");
            if (target_exists && std::filesystem::exists(expected, ec))
                same_target = std::filesystem::equivalent(target, expected, ec);
            if (ec) return conflict("cannot compare the document paths");
        }
        if (same_target) {
            std::ifstream stream(target, std::ios::binary);
            if (!stream) return conflict("cannot inspect the previously loaded document");
            std::ostringstream bytes;
            bytes << stream.rdbuf();
            if (!bytes || stream.bad()) return conflict("empty or unreadable document on disk");
            const auto disk = json::parse(bytes.str());
            if (!disk) return conflict("document on disk is no longer valid JSON");
            if (json::jcs_sha256_hex(*disk) != expected_target_jcs_sha256)
                return conflict("on-disk document changed since loaded/last saved by this session");
        }
    }
    return true;
}

bool save_project_recovery_snapshot_cpp(
    const std::filesystem::path &workspace_state_dir,
    const std::string &project_id,
    const std::filesystem::path &target_file_hint,
    const std::string &v2_json_text,
    const std::string &doc_sha256,
    const std::string &eng_input_sha256,
    std::string *error_out,
    const std::filesystem::path &asset_source_root,
    const std::string &session_id,
    std::uint64_t expected_base_generation,
    bool enforce_conflict_check,
    std::uint64_t *out_committed_generation,
    const RecoveryFaultHook *fault_hook) {
    if (!is_valid_uuid(project_id)) {
        if (error_out) *error_out = "Invalid project_id UUID for recovery snapshot";
        return false;
    }
    std::string perr;
    const auto parsed = json::parse(v2_json_text, &perr);
    if (!parsed.has_value()) {
        if (error_out) *error_out = "Recovery snapshot JSON parse failed: " + perr;
        return false;
    }

    const auto rec_dir = workspace_state_dir / "recovery" / project_id;
    std::error_code ec;
    create_directories_long_safe(rec_dir, ec);
    if (ec) {
        if (error_out) *error_out = "Failed to create recovery directory: " + ec.message();
        return false;
    }

    std::string lock_err;
    ScopedProjectLock rec_lock(rec_dir / "writer.lock", &lock_err);
    if (!rec_lock.locked()) {
        if (error_out) *error_out = lock_err;
        return false;
    }

    bool has_ptr = false;
    std::uint64_t cur_gen = 0;
    std::string cur_session;
    if (!read_committed_pointer_info(rec_dir, project_id, has_ptr, cur_gen, cur_session, error_out)) {
        return false;
    }
    if (enforce_conflict_check && has_ptr && cur_gen != expected_base_generation) {
        if (error_out) {
            *error_out = "Concurrent session conflict on project " + project_id +
                         ": committed generation " + std::to_string(cur_gen) +
                         " != session base generation " + std::to_string(expected_base_generation);
        }
        return false;
    }

    std::uint64_t max_seen_gen = cur_gen;
    for (const auto &fn : list_subdir_names_long_safe(rec_dir)) {
        if (fn.rfind("gen_", 0) == 0 && fn.size() > 4) {
            try {
                const auto gnum = static_cast<std::uint64_t>(std::stoull(fn.substr(4)));
                max_seen_gen = std::max(max_seen_gen, gnum);
            } catch (...) {
            }
        }
    }

    static std::atomic<std::uint64_t> stage_seq{1};
#ifdef _WIN32
    const unsigned long self_pid = static_cast<unsigned long>(GetCurrentProcessId());
#else
    const unsigned long self_pid = static_cast<unsigned long>(getpid());
#endif
    const std::string stage_name =
        ".s" + std::to_string(self_pid) + "_" + std::to_string(stage_seq.fetch_add(1));
    const auto stage_dir = rec_dir / stage_name;
    create_directories_long_safe(stage_dir, ec);
    if (ec) {
        if (error_out) *error_out = "Failed to create private recovery staging directory: " + ec.message();
        return false;
    }
    auto cleanup_stage = [&]() {
        remove_all_long_safe(stage_dir);
    };

    const std::uint64_t next_gen = max_seen_gen + 1;
    char gbuf[32]{};
    std::snprintf(gbuf, sizeof(gbuf), "gen_%06llu", static_cast<unsigned long long>(next_gen));
    const std::string gen_dir_name(gbuf);
    const auto gen_dir = rec_dir / gen_dir_name;

    const std::filesystem::path eff_asset_src =
        !asset_source_root.empty() ? asset_source_root : target_file_hint.parent_path();
    const auto asset_stage = stage_document_assets_cpp(*parsed, eff_asset_src, stage_dir, false);
    if (!asset_stage.ok) {
        cleanup_stage();
        if (error_out) *error_out = asset_stage.error_message;
        return false;
    }

    if (fault_hook && fault_hook->fail_at == RecoveryFaultHook::Stage::BeforeSnapshotWrite) {
        cleanup_stage();
        if (error_out) *error_out = "Simulated fault before recovery snapshot write";
        return false;
    }

    const auto snap_path = stage_dir / "snapshot.v2.json";
    auto w1 = atomic_write_file(snap_path, v2_json_text);
    if (!w1.ok) {
        cleanup_stage();
        if (error_out) *error_out = w1.error_message;
        return false;
    }

    if (fault_hook && fault_hook->fail_at == RecoveryFaultHook::Stage::AfterSnapshotBeforeManifest) {
        cleanup_stage();
        if (error_out) *error_out = "Simulated fault after snapshot write before manifest write";
        return false;
    }

    std::string rev_id;
    int doc_rev = 1;
    if (const auto *mo = parsed->find("metadata")) {
        if (mo->find("revision_id") && mo->find("revision_id")->is_string()) rev_id = mo->find("revision_id")->get_string();
        if (mo->find("document_revision")) mo->find("document_revision")->try_int(doc_rev);
    }
    const std::string actual_doc_sha = doc_sha256.empty() ? json::jcs_sha256_hex(*parsed) : doc_sha256;
    const std::string actual_eng_sha = eng_input_sha256.empty() ? compute_v2_engineering_input_sha256(*parsed) : eng_input_sha256;

    json::Value man{json::Object{}};
    man.set("document_version", "2.0");
    man.set("generation", static_cast<std::int64_t>(next_gen));
    man.set("base_generation", static_cast<std::int64_t>(cur_gen));
    man.set("session_id", session_id);
    man.set("project_id", project_id);
    man.set("revision_id", rev_id);
    man.set("document_revision", doc_rev);
    man.set("project_path", target_file_hint.filename().string());
    man.set("document_sha256", actual_doc_sha);
    man.set("engineering_input_sha256", actual_eng_sha);
    auto w2 = atomic_write_file(stage_dir / "manifest.v2.json", json::serialize_pretty(man));
    if (!w2.ok) {
        cleanup_stage();
        if (error_out) *error_out = w2.error_message;
        return false;
    }

    if (fault_hook && fault_hook->fail_at == RecoveryFaultHook::Stage::AfterManifestBeforeCommitPointer) {
        cleanup_stage();
        if (error_out) *error_out = "Simulated fault after manifest write before committed generation pointer";
        return false;
    }

    if (path_exists_long_safe(gen_dir, ec)) {
        cleanup_stage();
        if (error_out) *error_out = "Generation directory collision on " + gen_dir_name;
        return false;
    }
#ifdef _WIN32
    {
        const std::wstring src_w = to_win32_long_path(stage_dir);
        const std::wstring dst_w = to_win32_long_path(gen_dir);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
        bool renamed = false;
        DWORD last_err = 0;
        while (true) {
            if (MoveFileExW(src_w.c_str(), dst_w.c_str(), 0)) {
                renamed = true;
                break;
            }
            last_err = GetLastError();
            if ((last_err == ERROR_SHARING_VIOLATION || last_err == ERROR_ACCESS_DENIED) &&
                std::chrono::steady_clock::now() < deadline) {
                std::this_thread::sleep_for(std::chrono::milliseconds(15));
                continue;
            }
            break;
        }
        if (!renamed) {
            cleanup_stage();
            if (error_out) {
                *error_out = "Failed to promote staged recovery generation (Win32 error " +
                             std::to_string(last_err) + ")";
            }
            return false;
        }
    }
#else
    std::filesystem::rename(stage_dir, gen_dir, ec);
    if (ec) {
        cleanup_stage();
        if (error_out) *error_out = "Failed to promote staged recovery generation: " + ec.message();
        return false;
    }
#endif

    json::Value committed{json::Object{}};
    committed.set("document_version", "2.0");
    committed.set("generation", static_cast<std::int64_t>(next_gen));
    committed.set("generation_dir", gen_dir_name);
    committed.set("session_id", session_id);
    committed.set("project_id", project_id);
    committed.set("revision_id", rev_id);
    committed.set("document_revision", doc_rev);
    committed.set("document_sha256", actual_doc_sha);
    committed.set("engineering_input_sha256", actual_eng_sha);

    TransactionalFaultHook commit_hook;
    const TransactionalFaultHook *tx_hook = nullptr;
    if (fault_hook && fault_hook->fail_at == RecoveryFaultHook::Stage::AtCommitPointerReplace) {
        commit_hook.fail_at = TransactionalFaultHook::Stage::BeforeAtomicReplace;
        tx_hook = &commit_hook;
    }
    auto w3 = atomic_write_file(rec_dir / "committed.v2.json", json::serialize_pretty(committed), tx_hook);
    if (!w3.ok) {
        remove_all_long_safe(gen_dir);
        if (error_out) *error_out = w3.error_message;
        return false;
    }

    // Retain committed generation + previous valid generation; clean older ones only after commit succeeds.
    for (const auto &fn : list_subdir_names_long_safe(rec_dir)) {
        if (fn.rfind("gen_", 0) == 0 && fn.size() > 4) {
            try {
                const auto gnum = static_cast<std::uint64_t>(std::stoull(fn.substr(4)));
                if (gnum != cur_gen && gnum != next_gen && next_gen > 2 && gnum < next_gen - 1) {
                    remove_all_long_safe(rec_dir / fn);
                }
            } catch (...) {
            }
        }
    }

    if (out_committed_generation) *out_committed_generation = next_gen;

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
    std::string *error_out,
    const std::filesystem::path &asset_source_root) {
    if (!is_valid_uuid(project_id)) {
        if (error_out) *error_out = "Invalid project_id UUID for version snapshot";
        return false;
    }
    std::string perr;
    const auto parsed = json::parse(v2_json_text, &perr);
    if (!parsed.has_value()) {
        if (error_out) *error_out = "Version snapshot JSON parse failed: " + perr;
        return false;
    }
    const auto ver_root = workspace_state_dir / "versions" / project_id;
    const auto idx_path = ver_root / "index.v2.json";
    std::string idx_err;
    std::vector<DocumentVersionEntry> existing = list_project_versions_cpp(workspace_state_dir, project_id, &idx_err);
    if (!idx_err.empty()) {
        if (error_out) *error_out = idx_err;
        return false;
    }
    int max_v = 0;
    for (const auto &e : existing) max_v = std::max(max_v, e.version);
    const int next_v = max_v + 1;
    char dir_buf[64]{};
    std::snprintf(dir_buf, sizeof(dir_buf), "v%04d_%s", next_v, doc_sha256.substr(0, 12).c_str());
    const std::string rel_id(dir_buf);
    const auto ver_dir = ver_root / rel_id;
    const auto ver_file = ver_dir / "project.v2.json";

    const auto stage_res = stage_document_assets_cpp(*parsed, asset_source_root, ver_dir, false);
    if (!stage_res.ok) {
        if (error_out) *error_out = stage_res.error_message;
        return false;
    }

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
    std::string *error_out,
    const std::filesystem::path &restore_assets_to_root,
    std::uint64_t *out_generation,
    std::string *out_error_category,
    std::filesystem::path *out_verified_asset_root) {
    auto fail = [&](const char *cat, const std::string &msg) -> bool {
        if (out_error_category) *out_error_category = cat;
        if (error_out) *error_out = msg;
        return false;
    };
    if (!is_valid_uuid(project_id)) {
        return fail("invalid_project", "Invalid project_id UUID");
    }

    const auto rec_dir = workspace_state_dir / "recovery" / project_id;
    std::error_code ec;
    const auto committed_path = rec_dir / "committed.v2.json";
    std::filesystem::path gen_dir;
    std::filesystem::path snap_path;
    std::filesystem::path man_path;
    std::string committed_doc_sha;
    std::string committed_rev_id;
    int committed_doc_rev = 0;
    std::uint64_t gen_num = 0;
    bool has_committed_ptr = false;

    if (std::filesystem::exists(committed_path, ec)) {
        has_committed_ptr = true;
        std::ifstream cfs(committed_path, std::ios::binary);
        if (!cfs.is_open()) {
            return fail("corrupt_recovery", "Unable to open committed recovery pointer");
        }
        std::string ctxt((std::istreambuf_iterator<char>(cfs)), std::istreambuf_iterator<char>());
        std::string cerr;
        const auto cp = json::parse(ctxt, &cerr);
        if (!cp.has_value() || !cp->is_object()) {
            return fail("corrupt_recovery", "Committed recovery pointer corrupted: " + cerr);
        }
        if (!cp->find("project_id") || !cp->find("project_id")->is_string() ||
            cp->find("project_id")->get_string() != project_id) {
            return fail("corrupt_recovery", "Committed recovery pointer project_id mismatch");
        }
        const auto *gdv = cp->find("generation_dir");
        if (!gdv || !gdv->is_string() || gdv->get_string().empty() ||
            gdv->get_string().find('/') != std::string::npos ||
            gdv->get_string().find('\\') != std::string::npos ||
            gdv->get_string().find("..") != std::string::npos) {
            return fail("corrupt_recovery", "Committed recovery pointer has invalid generation_dir");
        }
        std::int64_t g = 0;
        if (!cp->find("generation") || !cp->find("generation")->try_i64(g) || g < 1 ||
            !cp->find("document_revision") || !cp->find("document_revision")->try_int(committed_doc_rev) ||
            committed_doc_rev < 1) {
            return fail("corrupt_recovery", "Committed recovery pointer has invalid generation or document revision");
        }
        gen_num = static_cast<std::uint64_t>(g);
        if (cp->find("document_sha256") && cp->find("document_sha256")->is_string()) {
            committed_doc_sha = cp->find("document_sha256")->get_string();
        }
        if (cp->find("revision_id") && cp->find("revision_id")->is_string()) {
            committed_rev_id = cp->find("revision_id")->get_string();
        }
        gen_dir = rec_dir / gdv->get_string();
        snap_path = gen_dir / "snapshot.v2.json";
        man_path = gen_dir / "manifest.v2.json";
    } else {
        gen_dir = rec_dir;
        snap_path = rec_dir / "last-valid.v2.json";
        man_path = rec_dir / "manifest.v2.json";
        if (!std::filesystem::exists(snap_path, ec) && !std::filesystem::exists(man_path, ec)) {
            return fail("missing_recovery", "No recovery snapshot found for project " + project_id);
        }
    }

    // Strictly require manifest to exist, open cleanly, parse as valid JSON, and carry required fields.
    std::ifstream mfs(man_path, std::ios::binary);
    if (!mfs.is_open()) {
        return fail("corrupt_recovery", "Required recovery manifest is missing or unreadable");
    }
    std::string mtext((std::istreambuf_iterator<char>(mfs)), std::istreambuf_iterator<char>());
    std::string merr;
    const auto mp = json::parse(mtext, &merr);
    if (!mp.has_value() || !mp->is_object()) {
        return fail("corrupt_recovery", "Recovery manifest corrupted: " + merr);
    }
    if (!mp->find("document_version") || !mp->find("document_version")->is_string() ||
        mp->find("document_version")->get_string() != "2.0") {
        return fail("corrupt_recovery", "Recovery manifest document_version invalid or missing");
    }
    if (!mp->find("project_id") || !mp->find("project_id")->is_string() ||
        mp->find("project_id")->get_string() != project_id) {
        return fail("corrupt_recovery", "Recovery manifest project_id mismatch");
    }
    const auto *es_v = mp->find("document_sha256");
    const auto *eh_v = mp->find("engineering_input_sha256");
    const auto *rid_v = mp->find("revision_id");
    int man_doc_rev = 0;
    const auto *dr_v = mp->find("document_revision");
    if (!es_v || !es_v->is_string() || es_v->get_string().size() != 64 ||
        !eh_v || !eh_v->is_string() || eh_v->get_string().size() != 64 ||
        !rid_v || !rid_v->is_string() || !is_valid_uuid(rid_v->get_string()) ||
        !dr_v || !dr_v->try_int(man_doc_rev) || man_doc_rev < 1) {
        return fail("corrupt_recovery", "Recovery manifest missing required digests or revision identity");
    }
    if (has_committed_ptr) {
        std::int64_t manifest_generation = 0;
        const auto *generation = mp->find("generation");
        if (!generation || !generation->try_i64(manifest_generation) || manifest_generation < 1 ||
            static_cast<std::uint64_t>(manifest_generation) != gen_num ||
            committed_doc_sha != es_v->get_string() || committed_rev_id != rid_v->get_string() ||
            committed_doc_rev != man_doc_rev) {
            return fail("corrupt_recovery", "Committed recovery pointer mismatches generation manifest");
        }
    }

    std::ifstream ifs(snap_path, std::ios::binary);
    if (!ifs.is_open()) {
        return fail("missing_recovery", "Recovery snapshot file is missing or unreadable");
    }
    std::string text((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    std::string perr;
    const auto parsed = json::parse(text, &perr);
    if (!parsed.has_value()) {
        return fail("corrupt_recovery", "Recovery snapshot corrupted: " + perr);
    }

    json::Value validated_v2;
    const auto norm = normalize_to_v2_document(*parsed, validated_v2);
    if (!norm.ok) {
        return fail(norm.error_category.c_str(), "Recovery snapshot schema validation failed: " + norm.error_message);
    }
    const auto *smeta = validated_v2.find("metadata");
    if (!smeta ||
        !smeta->find("project_id") || smeta->find("project_id")->get_string() != project_id ||
        !smeta->find("revision_id") || smeta->find("revision_id")->get_string() != rid_v->get_string()) {
        return fail("corrupt_recovery", "Recovery snapshot identity mismatches manifest");
    }
    int snap_doc_rev = 1;
    if (smeta->find("document_revision") && !smeta->find("document_revision")->try_int(snap_doc_rev)) {
        return fail("corrupt_recovery", "Recovery snapshot document_revision invalid");
    }
    if (snap_doc_rev != man_doc_rev) {
        return fail("corrupt_recovery", "Recovery snapshot document_revision mismatches manifest");
    }
    if (json::jcs_sha256_hex(*parsed) != es_v->get_string()) {
        return fail("corrupt_recovery", "Recovery snapshot failed JCS SHA-256 integrity verification");
    }
    if (compute_v2_engineering_input_sha256(validated_v2) != eh_v->get_string()) {
        return fail("corrupt_recovery", "Recovery snapshot failed engineering fingerprint verification");
    }

    std::string asset_cat, asset_det;
    if (!verify_document_assets_safe(validated_v2, gen_dir, &asset_cat, &asset_det)) {
        return fail(asset_cat.c_str(), asset_det);
    }
    if (!restore_assets_to_root.empty()) {
        const auto stage_res = stage_document_assets_cpp(validated_v2, gen_dir, restore_assets_to_root, false);
        if (!stage_res.ok) {
            return fail("corrupt_asset", stage_res.error_message);
        }
    }

    if (out_generation) *out_generation = gen_num;
    if (out_verified_asset_root) *out_verified_asset_root = gen_dir;
    out_v2_json_text = std::move(text);
    return true;
}

} // namespace lab
