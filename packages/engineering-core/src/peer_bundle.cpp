#include "lab/peer_bundle.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace lab {
namespace {

std::uint32_t crc32_ieee(const std::uint8_t *data, std::size_t len) {
    std::uint32_t crc = 0xFFFFFFFFu;
    for (std::size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
        }
    }
    return ~crc;
}

void write_le16(std::vector<std::uint8_t> &out, std::uint16_t v) {
    out.push_back(static_cast<std::uint8_t>(v & 0xFFu));
    out.push_back(static_cast<std::uint8_t>((v >> 8) & 0xFFu));
}

void write_le32(std::vector<std::uint8_t> &out, std::uint32_t v) {
    for (int i = 0; i < 4; ++i) out.push_back(static_cast<std::uint8_t>((v >> (8 * i)) & 0xFFu));
}

std::uint16_t read_le16(const std::uint8_t *p) {
    return static_cast<std::uint16_t>(p[0] | (static_cast<std::uint16_t>(p[1]) << 8));
}

std::uint32_t read_le32(const std::uint8_t *p) {
    return static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8) |
           (static_cast<std::uint32_t>(p[2]) << 16) | (static_cast<std::uint32_t>(p[3]) << 24);
}

std::string json_escape(const std::string &s) {
    std::string out;
    out.reserve(s.size() + 8);
    for (char c : s) {
        if (c == '\\') out += "\\\\";
        else if (c == '"') out += "\\\"";
        else if (c == '\n') out += "\\n";
        else if (c == '\r') out += "\\r";
        else out.push_back(c);
    }
    return out;
}

std::string serialize_manifest_json(const PeerBundleManifest &m) {
    std::ostringstream os;
    os << "{\n"
       << "  \"format\": \"aerobundle_v1\",\n"
       << "  \"project_name\": \"" << json_escape(m.project_name) << "\",\n"
       << "  \"author_handle\": \"" << json_escape(m.author_handle) << "\",\n"
       << "  \"note\": \"" << json_escape(m.note) << "\",\n"
       << "  \"validation_status\": \"" << json_escape(m.validation_status) << "\",\n"
       << "  \"parent_sha256\": \"" << json_escape(m.parent_sha256) << "\",\n"
       << "  \"ancestry\": [";
    for (std::size_t i = 0; i < m.ancestry.size(); ++i) {
        if (i > 0) os << ", ";
        os << "\"" << json_escape(m.ancestry[i]) << "\"";
    }
    os << "],\n  \"file_sha256\": {\n";
    std::size_t idx = 0;
    for (const auto &[k, v] : m.file_sha256) {
        os << "    \"" << json_escape(k) << "\": \"" << v << "\""
           << ((++idx < m.file_sha256.size()) ? "," : "") << "\n";
    }
    os << "  }\n}\n";
    return os.str();
}

void parse_manifest_json(const std::string &txt, PeerBundleManifest &m) {
    auto extract_str = [&](const std::string &key, const std::string &def) -> std::string {
        const std::string pat = "\"" + key + "\": \"";
        const auto p0 = txt.find(pat);
        if (p0 == std::string::npos) return def;
        const auto s = p0 + pat.size();
        const auto e = txt.find('"', s);
        return (e != std::string::npos) ? txt.substr(s, e - s) : def;
    };
    m.project_name = extract_str("project_name", "AerolabModel");
    m.author_handle = extract_str("author_handle", "peer");
    m.note = extract_str("note", "");
    m.validation_status = extract_str("validation_status", "UNVALIDATED_CUSTOM");
    m.parent_sha256 = extract_str("parent_sha256", "root");

    const auto f0 = txt.find("\"file_sha256\":");
    if (f0 != std::string::npos) {
        const auto b0 = txt.find('{', f0);
        const auto b1 = txt.find('}', b0);
        if (b0 != std::string::npos && b1 != std::string::npos) {
            std::istringstream ls(txt.substr(b0 + 1, b1 - b0 - 1));
            std::string ln;
            while (std::getline(ls, ln)) {
                const auto q0 = ln.find('"');
                if (q0 == std::string::npos) continue;
                const auto q1 = ln.find('"', q0 + 1);
                const auto q2 = ln.find('"', q1 + 1);
                const auto q3 = (q2 != std::string::npos) ? ln.find('"', q2 + 1) : std::string::npos;
                if (q1 != std::string::npos && q3 != std::string::npos) {
                    m.file_sha256[ln.substr(q0 + 1, q1 - q0 - 1)] = ln.substr(q2 + 1, q3 - q2 - 1);
                }
            }
        }
    }
}

} // namespace

std::string sha256_hex(const void *data, std::size_t len) {
    static constexpr std::uint32_t K[64] = {
        0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
        0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
        0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
        0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
        0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
        0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
        0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
        0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u,
    };
    auto rotr = [](std::uint32_t x, int n) { return (x >> n) | (x << (32 - n)); };
    std::uint32_t H[8]{0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au, 0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u};

    std::vector<std::uint8_t> msg(static_cast<const std::uint8_t *>(data), static_cast<const std::uint8_t *>(data) + len);
    const std::uint64_t bit_len = static_cast<std::uint64_t>(len) * 8ULL;
    msg.push_back(0x80u);
    while ((msg.size() % 64) != 56) msg.push_back(0x00u);
    for (int i = 7; i >= 0; --i) msg.push_back(static_cast<std::uint8_t>((bit_len >> (8 * i)) & 0xFFu));

    for (std::size_t off = 0; off < msg.size(); off += 64) {
        std::uint32_t w[64]{};
        for (int i = 0; i < 16; ++i) {
            w[i] = (static_cast<std::uint32_t>(msg[off + 4 * i]) << 24) |
                   (static_cast<std::uint32_t>(msg[off + 4 * i + 1]) << 16) |
                   (static_cast<std::uint32_t>(msg[off + 4 * i + 2]) << 8) |
                   static_cast<std::uint32_t>(msg[off + 4 * i + 3]);
        }
        for (int i = 16; i < 64; ++i) {
            const std::uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
            const std::uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        std::uint32_t a = H[0], b = H[1], c = H[2], d = H[3], e = H[4], f = H[5], g = H[6], h = H[7];
        for (int i = 0; i < 64; ++i) {
            const std::uint32_t S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
            const std::uint32_t ch = (e & f) ^ ((~e) & g);
            const std::uint32_t t1 = h + S1 + ch + K[i] + w[i];
            const std::uint32_t S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
            const std::uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            const std::uint32_t t2 = S0 + maj;
            h = g; g = f; f = e; e = d + t1;
            d = c; c = b; b = a; a = t1 + t2;
        }
        H[0] += a; H[1] += b; H[2] += c; H[3] += d; H[4] += e; H[5] += f; H[6] += g; H[7] += h;
    }

    static constexpr char kHex[] = "0123456789abcdef";
    std::string out(64, '0');
    for (int i = 0; i < 8; ++i) {
        for (int n = 0; n < 8; ++n) {
            out[i * 8 + n] = kHex[(H[i] >> ((7 - n) * 4)) & 0xFu];
        }
    }
    return out;
}

bool export_aerobundle_file(
    const std::string &out_zip_path,
    const PeerBundleManifest &manifest_in,
    const std::map<std::string, std::string> &payload_files,
    std::string *out_bundle_sha256) {
    PeerBundleManifest man = manifest_in;
    for (const auto &[k, v] : payload_files) {
        man.file_sha256[k] = sha256_hex_str(v);
    }

    std::map<std::string, std::string> all_files = payload_files;
    all_files["manifest.json"] = serialize_manifest_json(man);

    // Deterministic ZIP archive builder (Method 0 = STORED, compatible with all unzip/zipfile tools)
    std::vector<std::uint8_t> zip_bytes;
    struct CdEntry {
        std::string name;
        std::uint32_t crc;
        std::uint32_t size;
        std::uint32_t offset;
    };
    std::vector<CdEntry> cd;
    for (const auto &[name, content] : all_files) {
        const std::uint32_t off = static_cast<std::uint32_t>(zip_bytes.size());
        const auto *raw = reinterpret_cast<const std::uint8_t *>(content.data());
        const std::uint32_t sz = static_cast<std::uint32_t>(content.size());
        const std::uint32_t crc = crc32_ieee(raw, sz);
        cd.push_back({name, crc, sz, off});

        write_le32(zip_bytes, 0x04034b50u); // Local file header signature
        write_le16(zip_bytes, 20);          // Version needed
        write_le16(zip_bytes, 0);           // Flags
        write_le16(zip_bytes, 0);           // Method 0 = STORED
        write_le16(zip_bytes, 0);           // Time
        write_le16(zip_bytes, 0x5B7B);      // Fixed reproducible DOS date
        write_le32(zip_bytes, crc);
        write_le32(zip_bytes, sz);
        write_le32(zip_bytes, sz);
        write_le16(zip_bytes, static_cast<std::uint16_t>(name.size()));
        write_le16(zip_bytes, 0);
        zip_bytes.insert(zip_bytes.end(), name.begin(), name.end());
        zip_bytes.insert(zip_bytes.end(), raw, raw + sz);
    }

    const std::uint32_t cd_off = static_cast<std::uint32_t>(zip_bytes.size());
    for (const auto &e : cd) {
        write_le32(zip_bytes, 0x02014b50u); // Central directory signature
        write_le16(zip_bytes, 20);
        write_le16(zip_bytes, 20);
        write_le16(zip_bytes, 0);
        write_le16(zip_bytes, 0);
        write_le16(zip_bytes, 0);
        write_le16(zip_bytes, 0x5B7B);
        write_le32(zip_bytes, e.crc);
        write_le32(zip_bytes, e.size);
        write_le32(zip_bytes, e.size);
        write_le16(zip_bytes, static_cast<std::uint16_t>(e.name.size()));
        write_le16(zip_bytes, 0);
        write_le16(zip_bytes, 0);
        write_le16(zip_bytes, 0);
        write_le16(zip_bytes, 0);
        write_le32(zip_bytes, 0);
        write_le32(zip_bytes, e.offset);
        zip_bytes.insert(zip_bytes.end(), e.name.begin(), e.name.end());
    }
    const std::uint32_t cd_size = static_cast<std::uint32_t>(zip_bytes.size()) - cd_off;
    write_le32(zip_bytes, 0x06054b50u); // EOCD
    write_le16(zip_bytes, 0);
    write_le16(zip_bytes, 0);
    write_le16(zip_bytes, static_cast<std::uint16_t>(cd.size()));
    write_le16(zip_bytes, static_cast<std::uint16_t>(cd.size()));
    write_le32(zip_bytes, cd_size);
    write_le32(zip_bytes, cd_off);
    write_le16(zip_bytes, 0);

    std::ofstream ofs(out_zip_path, std::ios::binary | std::ios::trunc);
    if (!ofs.is_open()) return false;
    ofs.write(reinterpret_cast<const char *>(zip_bytes.data()), static_cast<std::streamsize>(zip_bytes.size()));
    if (!ofs.good()) return false;
    if (out_bundle_sha256) *out_bundle_sha256 = sha256_hex(zip_bytes.data(), zip_bytes.size());
    return true;
}

PeerBundleArchive import_and_verify_aerobundle_file(const std::string &zip_path) {
    PeerBundleArchive arch;
    std::ifstream ifs(zip_path, std::ios::binary);
    if (!ifs.is_open()) {
        arch.status_message = "Cannot open bundle file: " + zip_path;
        return arch;
    }
    const std::vector<std::uint8_t> buf((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    if (buf.size() < 22) {
        arch.status_message = "Truncated ZIP archive";
        return arch;
    }
    arch.bundle_sha256 = sha256_hex(buf.data(), buf.size());

    std::size_t pos = 0;
    while (pos + 30 <= buf.size()) {
        const std::uint32_t sig = read_le32(&buf[pos]);
        if (sig != 0x04034b50u) break;
        const std::uint16_t method = read_le16(&buf[pos + 8]);
        const std::uint32_t crc_exp = read_le32(&buf[pos + 14]);
        const std::uint32_t comp_sz = read_le32(&buf[pos + 18]);
        const std::uint16_t nlen = read_le16(&buf[pos + 26]);
        const std::uint16_t xlen = read_le16(&buf[pos + 28]);
        const std::size_t data_off = pos + 30 + nlen + xlen;
        if (data_off + comp_sz > buf.size() || method != 0) {
            arch.status_message = "Unsupported or corrupt ZIP entry";
            return arch;
        }
        const std::string name(reinterpret_cast<const char *>(&buf[pos + 30]), nlen);
        const std::uint32_t crc_got = crc32_ieee(&buf[data_off], comp_sz);
        if (crc_got != crc_exp) {
            arch.status_message = "CRC mismatch on entry: " + name;
            return arch;
        }
        arch.files[name] = std::string(reinterpret_cast<const char *>(&buf[data_off]), comp_sz);
        pos = data_off + comp_sz;
    }

    if (!arch.files.count("manifest.json")) {
        arch.status_message = "Missing manifest.json inside .aerobundle";
        return arch;
    }
    parse_manifest_json(arch.files["manifest.json"], arch.manifest);

    bool all_ok = true;
    for (const auto &[k, expected_sha] : arch.manifest.file_sha256) {
        if (!arch.files.count(k) || sha256_hex_str(arch.files[k]) != expected_sha) {
            all_ok = false;
            arch.status_message = "SHA-256 verification failed on " + k;
            break;
        }
    }
    arch.integrity_verified = all_ok;
    arch.valid = all_ok;
    if (all_ok) arch.status_message = "Verified .aerobundle SHA-256 (" + std::to_string(arch.files.size()) + " entries)";
    return arch;
}

PeerBundleDiff compare_aerobundles(const PeerBundleArchive &base_b, const PeerBundleArchive &next_b) {
    PeerBundleDiff d;
    for (const auto &[k, val] : next_b.files) {
        if (k == "manifest.json") continue;
        if (!base_b.files.count(k)) {
            d.entries.push_back({k, "ADDED"});
            ++d.added;
        } else if (base_b.files.at(k) != val) {
            d.entries.push_back({k, "MODIFIED"});
            ++d.modified;
        }
    }
    for (const auto &[k, val] : base_b.files) {
        if (k == "manifest.json") continue;
        if (!next_b.files.count(k)) {
            d.entries.push_back({k, "REMOVED"});
            ++d.removed;
        }
    }
    d.valid = true;
    return d;
}

HttpsFetchResult fetch_https_optional(const std::string &url) {
    HttpsFetchResult res;
    if (url.rfind("https://", 0) != 0 && url.rfind("http://", 0) != 0) {
        res.error_msg = "Only http:// or https:// URLs supported";
        return res;
    }
    for (char c : url) {
        if (c == '"' || c == '\'' || c == ';' || c == '&' || c == '|' || c == '`' || c == '$' || std::isspace(static_cast<unsigned char>(c))) {
            res.error_msg = "Invalid unsafe character in URL";
            return res;
        }
    }
#ifdef _WIN32
    // Use PowerShell Invoke-RestMethod with strict timeout if WinHTTP isn't linked directly, or curl.exe (built into Windows 10/11!)
    std::string cmd = "curl.exe -fsSL --max-time 6 \"" + url + "\"";
#else
    std::string cmd = "curl -fsSL --max-time 6 \"" + url + "\"";
#endif
#ifdef _WIN32
    FILE *pipe = _popen(cmd.c_str(), "rb");
#else
    FILE *pipe = popen(cmd.c_str(), "r");
#endif
    if (!pipe) {
        res.error_msg = "Offline / curl unavailable";
        return res;
    }
    char chunk[2048];
    while (std::size_t n = std::fread(chunk, 1, sizeof(chunk), pipe)) {
        res.body.append(chunk, n);
    }
#ifdef _WIN32
    const int rc = _pclose(pipe);
#else
    const int rc = pclose(pipe);
#endif
    res.ok = (rc == 0 && !res.body.empty());
    res.status_code = res.ok ? 200 : rc;
    if (!res.ok) res.error_msg = "Offline or unreachable URL (exit=" + std::to_string(rc) + ")";
    return res;
}

} // namespace lab
