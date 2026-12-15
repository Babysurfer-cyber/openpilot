#include <cassert>
#include <set>
#include <string>
#include "selfdrive/ui/qt/offroad/model_files.h"

int main() {
  using namespace model_files;

  // allowlist: split model files and the single-file comma model; nothing else
  assert(is_allowed_onnx("driving_vision.onnx"));
  assert(is_allowed_onnx("driving_policy.onnx"));
  assert(is_allowed_onnx("driving_off_policy.onnx"));
  assert(is_allowed_onnx("driving_supercombo.onnx"));
  assert(!is_allowed_onnx("driving_on_policy.onnx"));
  assert(!is_allowed_onnx("../driving_supercombo.onnx"));
  assert(!is_allowed_onnx("driving_supercombo.onnx.pkl"));

  // download sets
  assert(is_downloadable_set({"driving_vision.onnx", "driving_policy.onnx"}));
  assert(is_downloadable_set({"driving_vision.onnx", "driving_policy.onnx", "driving_off_policy.onnx"}));
  assert(!is_downloadable_set({"driving_vision.onnx"}));
  assert(is_downloadable_set({"driving_supercombo.onnx"}));
  assert(!is_downloadable_set({"driving_supercombo.onnx", "driving_vision.onnx"}));
  assert(!is_downloadable_set({}));

  // installed model detection: either the split set or the single-file set, complete
  std::set<std::string> present;
  auto exists = [&](const std::string &f) { return present.count(f) > 0; };
  assert(!has_installed_model(exists));
  present = {"driving_supercombo_tinygrad.pkl"};
  assert(!has_installed_model(exists));
  present = {"driving_supercombo_tinygrad.pkl", "driving_supercombo_metadata.pkl"};
  assert(has_installed_model(exists));
  present = {"driving_vision_tinygrad.pkl", "driving_policy_tinygrad.pkl", "driving_vision_metadata.pkl"};
  assert(!has_installed_model(exists));
  present.insert("driving_policy_metadata.pkl");
  assert(has_installed_model(exists));

  // built-in comma Scarab entry
  assert(comma_models().size() == 1);
  const BuiltinModel &scarab = comma_models()[0];
  assert(std::string(scarab.id) == "comma_scarab");
  assert(std::string(scarab.filename) == SUPERCOMBO_ONNX);
  assert(scarab.size == 69699274LL);
  assert(is_sha256_hex(scarab.sha256));
  assert(std::string(scarab.sha256) == "586696c9557db8523c1bf47d21e6dcb6bfd7a6076eab39e550dbaa21cf80840c");
  assert(comma_model_url(scarab) ==
         "https://huggingface.co/buckets/commaai/openpilot-lfs/resolve/sha256/586696c9557db8523c1bf47d21e6dcb6bfd7a6076eab39e550dbaa21cf80840c");
  assert(is_allowed_onnx(scarab.filename));
  assert(!is_sha256_hex("586696C9557DB8523C1BF47D21E6DCB6BFD7A6076EAB39E550DBAA21CF80840C"));
  assert(!is_sha256_hex("586696c9"));
  return 0;
}
