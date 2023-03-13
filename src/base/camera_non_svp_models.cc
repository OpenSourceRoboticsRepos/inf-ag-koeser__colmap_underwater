#include "base/camera_non_svp_models.h"

#include <unordered_map>

namespace colmap {

// Initialize params_info, model_name, num_params, model_id, etc.

#define CAMERA_NON_SVP_MODEL_CASE(CameraNonSvpModel)                         \
  const int CameraNonSvpModel::non_svp_model_id = InitializeNonSvpModelId(); \
  const std::string CameraNonSvpModel::non_svp_model_name =                  \
      CameraNonSvpModel::InitializeNonSvpModelName();                        \
  const size_t CameraNonSvpModel::num_params = InitializeNumParams();        \
  const std::string CameraNonSvpModel::params_info =                         \
      CameraNonSvpModel::InitializeNonSvpModelParamsInfo();

CAMERA_NON_SVP_MODEL_CASES

#undef CAMERA_NON_SVP_MODEL_CASE

std::unordered_map<std::string, int> InitializeCameraNonSvpModelNameToId() {
  std::unordered_map<std::string, int> camera_non_svp_model_name_to_id;

#define CAMERA_NON_SVP_MODEL_CASE(CameraNonSvpModel) \
  camera_non_svp_model_name_to_id.emplace(           \
      CameraNonSvpModel::non_svp_model_name,         \
      CameraNonSvpModel::non_svp_model_id);

  CAMERA_NON_SVP_MODEL_CASES

#undef CAMERA_NON_SVP_MODEL_CASE
  return camera_non_svp_model_name_to_id;
}

std::unordered_map<int, std::string> InitializeCameraNonSvpModelIdToName() {
  std::unordered_map<int, std::string> camera_non_svp_model_id_to_name;

#define CAMERA_NON_SVP_MODEL_CASE(CameraNonSvpModel) \
  camera_non_svp_model_id_to_name.emplace(           \
      CameraNonSvpModel::non_svp_model_id,           \
      CameraNonSvpModel::non_svp_model_name);

  CAMERA_NON_SVP_MODEL_CASES

#undef CAMERA_NON_SVP_MODEL_CASE
  return camera_non_svp_model_id_to_name;
}

static const std::unordered_map<std::string, int>
    CAMERA_NON_SVP_MODEL_NAME_TO_ID = InitializeCameraNonSvpModelNameToId();

static const std::unordered_map<int, std::string>
    CAMERA_NON_SVP_MODEL_ID_TO_NAME = InitializeCameraNonSvpModelIdToName();

bool ExistsCameraNonSvpModelWithName(const std::string& non_svp_model_name) {
  return CAMERA_NON_SVP_MODEL_NAME_TO_ID.count(non_svp_model_name) > 0;
}

bool ExistsCameraNonSvpModelWithId(const int non_svp_model_id) {
  return CAMERA_NON_SVP_MODEL_ID_TO_NAME.count(non_svp_model_id) > 0;
}

int CameraNonSvpModelNameToId(const std::string& non_svp_model_name) {
  const auto it = CAMERA_NON_SVP_MODEL_NAME_TO_ID.find(non_svp_model_name);
  if (it == CAMERA_NON_SVP_MODEL_NAME_TO_ID.end()) {
    return kInvalidCameraNonSvpModelId;
  } else {
    return it->second;
  }
}

std::string CameraNonSvpModelIdToName(const int non_svp_model_id) {
  const auto it = CAMERA_NON_SVP_MODEL_ID_TO_NAME.find(non_svp_model_id);
  if (it == CAMERA_NON_SVP_MODEL_ID_TO_NAME.end()) {
    return "";
  } else {
    return it->second;
  }
}

std::string CameraNonSvpModelParamsInfo(const int non_svp_model_id) {
  switch (non_svp_model_id) {
#define CAMERA_NON_SVP_MODEL_CASE(CameraNonSvpModel) \
  case CameraNonSvpModel::kNonSvpModelId:            \
    return CameraNonSvpModel::params_info;           \
    break;

    CAMERA_NON_SVP_MODEL_SWITCH_CASES

#undef CAMERA_NON_SVP_MODEL_CASE
  }
  return "Camera Non-Single-View-Point model does not exist";
}

size_t CameraNonSvpModelNumParams(const int non_svp_model_id) {
  switch (non_svp_model_id) {
#define CAMERA_NON_SVP_MODEL_CASE(CameraNonSvpModel) \
  case CameraNonSvpModel::kNonSvpModelId:            \
    return CameraNonSvpModel::num_params;            \
    break;

    CAMERA_NON_SVP_MODEL_SWITCH_CASES

#undef CAMERA_NON_SVP_MODEL_CASE
  }
  return 0;
}

bool CameraNonSvpModelVerifyParams(const int non_svp_model_id,
                                   const std::vector<double>& params) {
  switch (non_svp_model_id) {
#define CAMERA_NON_SVP_MODEL_CASE(CameraNonSvpModel)      \
  case CameraNonSvpModel::kNonSvpModelId:                 \
    if (params.size() == CameraNonSvpModel::num_params) { \
      return true;                                        \
    }                                                     \
    break;

    CAMERA_NON_SVP_MODEL_SWITCH_CASES

#undef CAMERA_NON_SVP_MODEL_CASE
  }
  return false;
}

}  // namespace colmap