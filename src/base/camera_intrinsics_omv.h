#ifndef CAMERAINTRINSICSOMV_H
#define CAMERAINTRINSICSOMV_H

#include "base/camera_models.h"
#include "base/camera_non_svp_models.h"
#include "base/pose.h"
#include "base/camera.h"
#include "feature/extraction.h"
#include "ui/options_widget.h"
#include "ui/qt_utils.h"
#include "ui/thread_control_widget.h"
#include <map>

#include <yaml-cpp/yaml.h>

namespace colmap {
  struct CameraIntrinsicsOMV
  {
  public:

    CameraIntrinsicsOMV();

    /**
   * @brief version in case we need to modify the format later, just to distinguish
   */
    std::string version_;

    /**
   * @brief name can be any descriptive name, such as Anton-Camera-CoRaMo-2
   */
    std::string name_;

    /**
   * @brief width in pixels
   */
    int width_;
    /**
   * @brief height in pixels
   */
    int height_;

    /**
   * @brief reference_frame what is the coordinate system reference ? What is the UTM zone ?
   * could be LOCAL, in case we work in the pool
   */
    std::string reference_frame_;

    /**
   * @brief reference_offset to avoid small differences of large numbers, we can consider this reference offset
   * (to be added to cam_to_world_translation)
   */
    std::vector<double> reference_offset_;

    /**
   * @brief cam_to_world_rotation_rowmajor a Euclidean 3D point in camera coordinates X_C is transformed into a
   * 3D point X_W in world coordinates by X_W = cam_to_world_rotation * X_C + cam_to_world_translation
   */
    std::vector<int> cam_to_world_rotation_rowmajor_;
    std::vector<int> cam_to_world_translation_;

    void set_cam_to_world_translation_from_image(Image image);


    /**
   * @brief model any of the omv-colmap types
   */
    std::string model_;
    /**
   * @brief parameters like in colmap, number depends on model
   */
    std::vector<double> parameters_;

    std::string get_parameters_comma_separated();

    std::string non_svp_model_;
    std::vector<double> non_svp_parameters_;

    /**
   * @brief response_values if we measure an RGB value of [7,8,250]
   * the corrected value should be response_values.r(7), response_values.g(8), response_values.b(250)
   * applying this transform makes the numbers linear: doubling the exposure time will produces
   * twice as high pixel values
   */
    std::vector<std::map<double, double>> response_values_;

    /**
     * @brief response_function_type_ radiometric response function
     */
    std::string response_function_type_;

    /**
     * @brief reference_type_  while the response curve only makes the pixel values linear, it is practically only defined up to scale
     * here we can provide the absolute reference, e.g. in case we have to divide the mitsuba rendering (in double)
     * by 1500 to bring the values to [0..255], or for a real camera, scaling effects by exposure time or ISO

     */
    std::string reference_type_;

    /**
     * @brief reference_exposure a value of "1" in the response-corrected value, corresponds to this actual exposure
     */
    std::vector<double> reference_exposure_;

    /**
     * @brief focus_distance_ focus distance in meters
     */
    double focus_distance_;

    /**
     * @brief aperture_radius_ aperture radius in meters
     */
    double aperture_radius_;


    /**
    * reads the YAML format. Must be encased in "camera" node
    */
    CameraIntrinsicsOMV(YAML::Node camerafile);

    CameraIntrinsicsOMV(Camera camera);

    Camera get_colmap_camera();

    /**
     * @brief get_yaml returns the camera in YAML, encased in a singular "camera" node
     * @return
     */
    YAML::Node get_yaml();

    /**
     * @brief export_yaml saves the camera as YAML at the path
     * @param path
     */
    void export_yaml(std::string path);

  };
}

#endif // CAMERAINTRINSICSOMV_H
