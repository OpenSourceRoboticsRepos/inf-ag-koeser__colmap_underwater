#include "camera_intrinsics_omv.h"


colmap::CameraIntrinsicsOMV::CameraIntrinsicsOMV()
{

}

std::string colmap::CameraIntrinsicsOMV::get_parameters_comma_separated() {
  std::string parameterstring;
  for(unsigned int i=0;i<parameters_.size();i++) {
    parameterstring.append(std::to_string(parameters_.at(i)));
    if (i < parameters_.size()-1) {
      parameterstring.append(", ");
    }
  }
  return parameterstring;
}

colmap::CameraIntrinsicsOMV::CameraIntrinsicsOMV(YAML::Node camerafile) {

  YAML::Node camera = camerafile["camera"];


  name_ = camera["name"].as<std::string>();
  version_ = camera["version"].as<std::string>();
  reference_frame_ = camera["reference_frame"].as<std::string>();
  model_ = camera["model"].as<std::string>();
  non_svp_model_ = camera["non_svp_model"].as<std::string>();
  width_ = camera["width"].as<int>();
  height_ = camera["height"].as<int>();

  auto reference_offset_yaml = camera["reference_offset"].as<YAML::Node>();
  for(YAML::const_iterator it=reference_offset_yaml.begin();it!=reference_offset_yaml.end();++it) {
    reference_offset_.push_back(it->as<double>());
  }

  auto cam_to_world_rotation_rowmajor_yaml = camera["cam_to_world_rotation_rowmajor"].as<YAML::Node>();
  for(YAML::const_iterator it=cam_to_world_rotation_rowmajor_yaml.begin();it!=cam_to_world_rotation_rowmajor_yaml.end();++it) {
    cam_to_world_rotation_rowmajor_.push_back(it->as<int>());
  }

  auto cam_to_world_translation = camera["cam_to_world_translation"].as<YAML::Node>();
  for(YAML::const_iterator it=cam_to_world_translation.begin();it!=cam_to_world_translation.end();++it) {
    cam_to_world_translation_.push_back(it->as<int>());
  }

  auto parameters = camera["parameters"].as<YAML::Node>();
  for(YAML::const_iterator it=parameters.begin();it!=parameters.end();++it) {
    parameters_.push_back(it->as<double>());
  }

  auto non_svp_parameters = camera["non_svp_parameters"].as<YAML::Node>();
  for(YAML::const_iterator it=non_svp_parameters.begin();it!=non_svp_parameters.end();++it) {
    non_svp_parameters_.push_back(it->as<double>());
  }

  auto response_values_yaml = camera["response_values"];
  for (YAML::const_iterator it = response_values_yaml.begin();it != response_values_yaml.end(); ++it) {
    YAML::Node response_values_map = it->as<YAML::Node>();
    std::map<double, double> value_pairs;
    for (YAML::const_iterator at = response_values_map.begin();at != response_values_map.end(); ++at) {
      assert(at->size() == 1);
      YAML::Node::const_iterator sub_it = at->begin(); //
      double key = sub_it->first.as<double>();
      double value = sub_it->second.as<double>();
      value_pairs[key] = value;
    }
    response_values_.push_back(value_pairs);
  }

  // TODO remove
//  export_to_yaml();
}

YAML::Node colmap::CameraIntrinsicsOMV::export_to_yaml()
{
//  YAML::Node intrinsics;
//  intrinsics["width"] = width_;
//  intrinsics["height"] = height_;

////  if(reference_offset_.size()>0) {
////    for(double ref_offset : reference_offset_) {
//////      intrinsics["reference_offset"].push_back(ref_offset);
////    }
////  }


//  YAML::Node camera;
//  camera["camera"] = intrinsics;

//  std::cout << intrinsics["width"].as<std::string>();
  return YAML::Node();
}
