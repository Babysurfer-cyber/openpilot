#pragma once

// Model file rules shared by the model selector and the settings button (plain C++, no Qt).

#include <cctype>
#include <set>
#include <string>
#include <vector>

namespace model_files {

constexpr const char *SUPERCOMBO_ONNX = "driving_supercombo.onnx";

// Downloadable ONNX file names (allowlist).
inline bool is_allowed_onnx(const std::string &filename) {
  static const std::set<std::string> allowed = {
    "driving_policy.onnx",
    "driving_vision.onnx",
    "driving_off_policy.onnx",
    SUPERCOMBO_ONNX,
  };
  return allowed.count(filename) > 0;
}

// A split model needs at least vision + policy. A single-file comma model (e.g. Scarab) is exactly
// driving_supercombo.onnx; mixing it with split files is rejected.
inline bool is_downloadable_set(const std::set<std::string> &files) {
  if (files.count(SUPERCOMBO_ONNX)) return files.size() == 1;
  return files.size() >= 2;
}

// Compiled files /data/models must hold for modeld to use it (see selfdrive/modeld/modeld.py).
inline const std::vector<std::vector<std::string>> &installed_model_sets() {
  static const std::vector<std::vector<std::string>> sets = {
    {"driving_vision_tinygrad.pkl", "driving_policy_tinygrad.pkl", "driving_vision_metadata.pkl", "driving_policy_metadata.pkl"},
    {"driving_supercombo_tinygrad.pkl", "driving_supercombo_metadata.pkl"},
  };
  return sets;
}

// exists_nonempty(filename) -> true when /data/models/<filename> exists and is not empty.
template <typename ExistsNonEmpty>
bool has_installed_model(ExistsNonEmpty exists_nonempty) {
  for (const auto &files : installed_model_sets()) {
    bool ok = true;
    for (const auto &f : files) ok = ok && exists_nonempty(f);
    if (ok) return true;
  }
  return false;
}

// Official comma models, downloaded by content hash from comma's public model bucket
// (the same files comma's openpilot fetches). The sha256 and size are checked after download.
constexpr const char *COMMA_MODEL_URL_PREFIX = "https://huggingface.co/buckets/commaai/openpilot-lfs/resolve/sha256/";

struct BuiltinModel {
  const char *id;
  const char *name;
  const char *added_at;
  const char *filename;
  long long size;
  const char *sha256;
};

inline const std::vector<BuiltinModel> &comma_models() {
  static const std::vector<BuiltinModel> models = {
    // comma openpilot 1.0 default driving model ("Scarab Model (model rename) (#39636)")
    {"comma_scarab", "comma Scarab", "2026-12-14", SUPERCOMBO_ONNX, 69699274LL,
     "586696c9557db8523c1bf47d21e6dcb6bfd7a6076eab39e550dbaa21cf80840c"},
  };
  return models;
}

inline bool is_sha256_hex(const std::string &s) {
  if (s.size() != 64) return false;
  for (char c : s) {
    if (!std::isxdigit(static_cast<unsigned char>(c)) || std::isupper(static_cast<unsigned char>(c))) return false;
  }
  return true;
}

inline std::string comma_model_url(const BuiltinModel &m) {
  return std::string(COMMA_MODEL_URL_PREFIX) + m.sha256;
}

}  // namespace model_files
