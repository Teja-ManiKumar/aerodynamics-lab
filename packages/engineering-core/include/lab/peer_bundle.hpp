#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace lab {

struct PeerBundleManifest {
    std::string project_name = "AerolabModel";
    std::string author_handle = "peer_engineer";
    std::string note = "Baseline design";
    std::string validation_status = "UNVALIDATED_CUSTOM";
    std::string parent_sha256 = "root";
    std::vector<std::string> ancestry;
    std::map<std::string, std::string> file_sha256;
};

struct PeerBundleArchive {
    bool valid = false;
    bool integrity_verified = false;
    std::string bundle_sha256;
    PeerBundleManifest manifest;
    std::map<std::string, std::string> files; // archive relative path -> raw bytes
    std::string status_message;
};

struct PeerBundleDiffEntry {
    std::string path;
    std::string change_kind; // ADDED | REMOVED | MODIFIED
};

struct PeerBundleDiff {
    bool valid = false;
    int added = 0;
    int modified = 0;
    int removed = 0;
    std::vector<PeerBundleDiffEntry> entries;
};

struct HttpsFetchResult {
    bool ok = false;
    int status_code = 0;
    std::string body;
    std::string error_msg;
};

// Standard FIPS 180-4 SHA-256 hex digest in pure C++20.
std::string sha256_hex(const void *data, std::size_t len);
inline std::string sha256_hex_str(const std::string &s) { return sha256_hex(s.data(), s.size()); }

// Export self-contained .aerobundle (standard ZIP container + SHA-256 manifest + ancestry chain).
bool export_aerobundle_file(
    const std::string &out_zip_path,
    const PeerBundleManifest &manifest_in,
    const std::map<std::string, std::string> &payload_files,
    std::string *out_bundle_sha256 = nullptr);

// Import and verify .aerobundle CRC32 + per-file SHA-256 integrity strictly.
PeerBundleArchive import_and_verify_aerobundle_file(const std::string &zip_path);

// Compare two .aerobundle snapshots for serverless peer handoff review.
PeerBundleDiff compare_aerobundles(const PeerBundleArchive &base_b, const PeerBundleArchive &next_b);

// Optional on-demand HTTPS GET (WinHTTP on Windows / curl CLI on Unix); zero startup calls, safe offline fallback.
HttpsFetchResult fetch_https_optional(const std::string &url);

} // namespace lab
