#include "camera_intrinsics_omv.h"
#include <fstream>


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
  auto retval = get_yaml();
  auto retcam = retval["camera"];
  std::cout << "Returned width is " << retcam["width"].as<std::string>() << std::endl;
  export_yaml("/home/lppetersen/Desktop/exported_yaml.yaml");
}

colmap::CameraIntrinsicsOMV::CameraIntrinsicsOMV(colmap::Camera camera)
{
  CHECK(camera.VerifyParams());

  name_ = "Camera exported from colmap";
  model_ = camera.ModelName();
  width_ = camera.Width();
  height_ = camera.Height();

  for(double p : camera.Params()) {
    parameters_.push_back(p);
  }

  for(double p : camera.NonSvpParams()) {
    non_svp_parameters_.push_back(p);
  }

}

colmap::Camera colmap::CameraIntrinsicsOMV::get_colmap_camera()
{
  class Camera camera;
  camera.SetModelIdFromName(model_);
  camera.SetWidth(width_);
  camera.SetHeight(height_);

  camera.Params().clear();
  for(auto p : parameters_) {
    camera.Params().push_back(p);
  }

  for(auto p : non_svp_parameters_) {
    camera.NonSvpParams().push_back(p);
  }

  CHECK(camera.VerifyParams());
  return camera;
}

YAML::Node colmap::CameraIntrinsicsOMV::get_yaml()
{
  YAML::Node intrinsics;

  intrinsics["name"] = name_;
  intrinsics["version"] = version_;
  intrinsics["reference_frame"] = reference_frame_;
  intrinsics["model"] = model_;
  intrinsics["non_svp_model"] = non_svp_model_;
  intrinsics["width"] = width_;
  intrinsics["height"] = height_;

  if(reference_offset_.size()>0) {
    for(auto ref_offset : reference_offset_) {
      intrinsics["reference_offset"].push_back(ref_offset);
    }
  }

  if(cam_to_world_rotation_rowmajor_.size()>0) {
    for(auto rowmajor : cam_to_world_rotation_rowmajor_) {
      intrinsics["cam_to_world_rotation_rowmajor"].push_back(rowmajor);
    }
  }

  if(cam_to_world_translation_.size()>0) {
    for(auto translation : cam_to_world_translation_) {
      intrinsics["cam_to_world_translation"].push_back(translation);
    }
  }

  if(parameters_.size()>0) {
    for(auto parameter : parameters_) {
      intrinsics["parameters"].push_back(parameter);
    }
  }

  if(reference_offset_.size()>0) {
    for(auto parameter : non_svp_parameters_) {
      intrinsics["non_svp_parameters"].push_back(parameter);
    }
  }


  int i = 0;
  for(std::map<double, double> values : response_values_) {
    for(std::map<double, double>::const_iterator it = values.begin(); it != values.end(); it++)
    {
        intrinsics["response_values"][i][it->first] = it->second;
    }
    i++;
  }


  YAML::Node camera;
  camera["camera"] = intrinsics;

  return camera;
}

void colmap::CameraIntrinsicsOMV::export_yaml(std::string path)
{
  YAML::Node camera = get_yaml();
  YAML::Emitter out;
  out << YAML::Flow;
  out << YAML::TrueFalseBool;
  out << camera;
  std::ofstream fout(path);
  fout << out.c_str(); // dump it back into the file

}
