// Copyright (c) 2018, ETH Zurich and UNC Chapel Hill.
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//
//     * Neither the name of ETH Zurich and UNC Chapel Hill nor the names of
//       its contributors may be used to endorse or promote products derived
//       from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
//
// Author: Johannes L. Schoenberger (jsch-at-demuc-dot-de)

#include "ui/feature_extraction_widget.h"

#include "base/camera_models.h"
#include "base/camera_non_svp_models.h"
#include "base/pose.h"
#include "feature/extraction.h"
#include "ui/options_widget.h"
#include "ui/qt_utils.h"
#include "ui/thread_control_widget.h"
#include <map>

#ifdef YAML_ENABLED
#include <yaml-cpp/yaml.h>
#include <fstream>
#endif
#include <yaml-cpp/yaml.h>

namespace colmap {


  class CameraIntrinsics {

  public:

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
    std::vector<float> reference_offset_;

    /**
     * @brief cam_to_world_rotation_rowmajor a Euclidean 3D point in camera coordinates X_C is transformed into a
     * 3D point X_W in world coordinates by X_W = cam_to_world_rotation * X_C + cam_to_world_translation
     */
    std::vector<int> cam_to_world_rotation_rowmajor_;
    std::vector<int> cam_to_world_translation_;


    /**
     * @brief model any of the omv-colmap types
     */
    std::string model_;
    /**
     * @brief parameters like in colmap, number depends on model
     */
    std::vector<float> parameters_;

    std::string get_parameters_comma_separated() {
      std::string parameterstring;
      for(unsigned int i=0;i<parameters_.size();i++) {
        parameterstring.append(std::to_string(parameters_.at(i)));
        if (i < parameters_.size()-1) {
          parameterstring.append(", ");
        }
      }
      return parameterstring;
    }

    std::string non_svp_model_;
    std::vector<float> non_svp_parameters_;

    /**
     * @brief response_values if we measure an RGB value of [7,8,250]
     * the corrected value should be response_values.r(7), response_values.g(8), response_values.b(250)
     * applying this transform makes the numbers linear: doubling the exposure time will produces
     * twice as high pixel values
     */
    std::vector<std::map<float, float>> response_values_;

    /**
     * reads the YAML format. Must be encased in "camera" node

    */
    CameraIntrinsics(YAML::Node camerafile) {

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
        reference_offset_.push_back(it->as<float>());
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
        parameters_.push_back(it->as<float>());
      }

      auto non_svp_parameters = camera["non_svp_parameters"].as<YAML::Node>();
      for(YAML::const_iterator it=non_svp_parameters.begin();it!=non_svp_parameters.end();++it) {
        non_svp_parameters_.push_back(it->as<float>());
      }

      auto response_values_yaml = camera["response_values"];
      for (YAML::const_iterator it = response_values_yaml.begin();it != response_values_yaml.end(); ++it) {
        YAML::Node response_values_map = it->as<YAML::Node>();
        std::map<float, float> value_pairs;
        for (YAML::const_iterator at = response_values_map.begin();at != response_values_map.end(); ++at) {
          assert(at->size() == 1);
          YAML::Node::const_iterator sub_it = at->begin(); //
          float key = sub_it->first.as<float>();
          float value = sub_it->second.as<float>();
          value_pairs[key] = value;
        }
        response_values_.push_back(value_pairs);
      }
    }
  };


class ExtractionWidget : public OptionsWidget {
 public:
  ExtractionWidget(QWidget* parent, OptionManager* options);

  virtual void Run() = 0;

 protected:
  OptionManager* options_;
  ThreadControlWidget* thread_control_widget_;
};

class SIFTExtractionWidget : public ExtractionWidget {
 public:
  SIFTExtractionWidget(QWidget* parent, OptionManager* options);

  void Run() override;
};

class ImportFeaturesWidget : public ExtractionWidget {
 public:
  ImportFeaturesWidget(QWidget* parent, OptionManager* options);

  void Run() override;

 private:
  std::string import_path_;
};

ExtractionWidget::ExtractionWidget(QWidget* parent, OptionManager* options)
    : OptionsWidget(parent),
      options_(options),
      thread_control_widget_(new ThreadControlWidget(this)) {}

SIFTExtractionWidget::SIFTExtractionWidget(QWidget* parent,
                                           OptionManager* options)
    : ExtractionWidget(parent, options) {
  AddOptionDirPath(&options->image_reader->mask_path, "mask_path");
  AddOptionFilePath(&options->image_reader->camera_mask_path,
                    "camera_mask_path");

  AddOptionInt(&options->sift_extraction->max_image_size, "max_image_size");
  AddOptionInt(&options->sift_extraction->max_num_features, "max_num_features");
  AddOptionInt(&options->sift_extraction->first_octave, "first_octave", -5);
  AddOptionInt(&options->sift_extraction->num_octaves, "num_octaves");
  AddOptionInt(&options->sift_extraction->octave_resolution,
               "octave_resolution");
  AddOptionDouble(&options->sift_extraction->peak_threshold, "peak_threshold",
                  0.0, 1e7, 0.00001, 5);
  AddOptionDouble(&options->sift_extraction->edge_threshold, "edge_threshold");
  AddOptionBool(&options->sift_extraction->estimate_affine_shape,
                "estimate_affine_shape");
  AddOptionInt(&options->sift_extraction->max_num_orientations,
               "max_num_orientations");
  AddOptionBool(&options->sift_extraction->upright, "upright");
  AddOptionBool(&options->sift_extraction->domain_size_pooling,
                "domain_size_pooling");
  AddOptionDouble(&options->sift_extraction->dsp_min_scale, "dsp_min_scale",
                  0.0, 1e7, 0.00001, 5);
  AddOptionDouble(&options->sift_extraction->dsp_max_scale, "dsp_max_scale",
                  0.0, 1e7, 0.00001, 5);
  AddOptionInt(&options->sift_extraction->dsp_num_scales, "dsp_num_scales", 1);

  AddOptionInt(&options->sift_extraction->num_threads, "num_threads", -1);
  AddOptionBool(&options->sift_extraction->use_gpu, "use_gpu");
  AddOptionText(&options->sift_extraction->gpu_index, "gpu_index");
}

void SIFTExtractionWidget::Run() {
  WriteOptions();

  ImageReaderOptions reader_options = *options_->image_reader;
  reader_options.database_path = *options_->database_path;
  reader_options.image_path = *options_->image_path;

  Thread* extractor =
      new SiftFeatureExtractor(reader_options, *options_->sift_extraction);
  thread_control_widget_->StartThread("Extracting...", true, extractor);
}

ImportFeaturesWidget::ImportFeaturesWidget(QWidget* parent,
                                           OptionManager* options)
    : ExtractionWidget(parent, options) {
  AddOptionDirPath(&import_path_, "import_path");
}

void ImportFeaturesWidget::Run() {
  WriteOptions();

  if (!ExistsDir(import_path_)) {
    QMessageBox::critical(this, "", tr("Path is not a directory"));
    return;
  }

  ImageReaderOptions reader_options = *options_->image_reader;
  reader_options.database_path = *options_->database_path;
  reader_options.image_path = *options_->image_path;

  Thread* importer = new FeatureImporter(reader_options, import_path_);
  thread_control_widget_->StartThread("Importing...", true, importer);
}

FeatureExtractionWidget::FeatureExtractionWidget(QWidget* parent,
                                                 OptionManager* options)
    : parent_(parent), options_(options) {
  // Do not change flag, to make sure feature database is not accessed from
  // multiple threads
  setWindowFlags(Qt::Window);
  setWindowTitle("Feature extraction");

  QGridLayout* grid = new QGridLayout(this);

  grid->addWidget(CreateCameraModelBox(), 0, 0);
  grid->addWidget(CreateCameraNonSvpModelbox(), 1, 0);
  grid->addWidget(CreateReadPosePriorBox(), 2, 0);

  tab_widget_ = new QTabWidget(this);

  QScrollArea* extraction_widget = new QScrollArea(this);
  extraction_widget->setAlignment(Qt::AlignHCenter);
  extraction_widget->setWidget(new SIFTExtractionWidget(this, options));
  tab_widget_->addTab(extraction_widget, tr("Extract"));

  QScrollArea* import_widget = new QScrollArea(this);
  import_widget->setAlignment(Qt::AlignHCenter);
  import_widget->setWidget(new ImportFeaturesWidget(this, options));
  tab_widget_->addTab(import_widget, tr("Import"));

  grid->addWidget(tab_widget_);

  QPushButton* extract_button = new QPushButton(tr("Extract"), this);
  connect(extract_button, &QPushButton::released, this,
          &FeatureExtractionWidget::Extract);
  grid->addWidget(extract_button, grid->rowCount(), 0);
}

QGroupBox* FeatureExtractionWidget::CreateCameraModelBox() {
  camera_model_ids_.clear();

  camera_model_cb_ = new QComboBox(this);

#define CAMERA_MODEL_CASE(CameraModel)                                     \
  camera_model_cb_->addItem(                                               \
      QString::fromStdString(CameraModelIdToName(CameraModel::model_id))); \
  camera_model_ids_.push_back(static_cast<int>(CameraModel::model_id));

  CAMERA_MODEL_CASES

#undef CAMERA_MODEL_CASE

  camera_params_exif_rb_ = new QRadioButton(tr("Parameters from EXIF"), this);
  camera_params_exif_rb_->setChecked(true);

  camera_params_custom_rb_ = new QRadioButton(tr("Custom parameters"), this);
  camera_params_load_custom_pb_ = new QPushButton(tr("Load"), this);
  camera_params_load_custom_pb_->setEnabled(false);

  camera_params_info_ = new QLabel(tr(""), this);
  QPalette pal = QPalette(camera_params_info_->palette());
  pal.setColor(QPalette::WindowText, QColor(130, 130, 130));
  camera_params_info_->setPalette(pal);

  camera_params_text_ = new QLineEdit(this);
  camera_params_text_->setEnabled(false);

  single_camera_cb_ = new QCheckBox("Shared for all images", this);
  single_camera_cb_->setChecked(true);

  single_camera_per_folder_cb_ = new QCheckBox("Shared per sub-folder", this);
  single_camera_per_folder_cb_->setChecked(false);

  QGroupBox* box = new QGroupBox(tr("Camera model"), this);

  QVBoxLayout* vbox = new QVBoxLayout(box);

  QHBoxLayout* hbox_custom_calibration = new QHBoxLayout(box);
  hbox_custom_calibration->addWidget(camera_params_custom_rb_);
  hbox_custom_calibration->addWidget(camera_params_load_custom_pb_);

  vbox->addWidget(camera_model_cb_);
  vbox->addWidget(camera_params_info_);
  vbox->addWidget(single_camera_cb_);
  vbox->addWidget(single_camera_per_folder_cb_);
  vbox->addWidget(camera_params_exif_rb_);
  vbox->addLayout(hbox_custom_calibration);
  vbox->addWidget(camera_params_text_);
  vbox->addStretch(1);

  box->setLayout(vbox);

  SelectCameraModel(camera_model_cb_->currentIndex());

  connect(camera_model_cb_,
          (void (QComboBox::*)(int)) & QComboBox::currentIndexChanged, this,
          &FeatureExtractionWidget::SelectCameraModel);
  connect(camera_params_exif_rb_, &QRadioButton::clicked, camera_params_text_,
          &QLineEdit::setDisabled);
  connect(camera_params_custom_rb_, &QRadioButton::clicked, camera_params_text_,
          &QLineEdit::setEnabled);
  connect(camera_params_exif_rb_, &QRadioButton::clicked, camera_params_load_custom_pb_,
          &QPushButton::setDisabled);
  connect(camera_params_custom_rb_, &QRadioButton::clicked, camera_params_load_custom_pb_,
          &QPushButton::setEnabled);
  connect(camera_params_load_custom_pb_, &QPushButton::clicked,
          this, &FeatureExtractionWidget::LoadCameraParametersFromFile);

  return box;
}

QGroupBox* FeatureExtractionWidget::CreateCameraNonSvpModelbox() {
  camera_non_svp_model_ids_.clear();

  camera_non_svp_model_cb_ = new QComboBox(this);

  camera_non_svp_model_cb_->addItem(QString::fromStdString("NONE"));
  camera_non_svp_model_ids_.push_back(kInvalidCameraNonSvpModelId);
#define CAMERA_NON_SVP_MODEL_CASE(CameraNonSvpModel)                    \
  camera_non_svp_model_cb_->addItem(QString::fromStdString(             \
      CameraNonSvpModelIdToName(CameraNonSvpModel::non_svp_model_id))); \
  camera_non_svp_model_ids_.push_back(                                  \
      static_cast<int>(CameraNonSvpModel::non_svp_model_id));

  CAMERA_NON_SVP_MODEL_CASES

#undef CAMERA_NON_SVP_MODEL_CASE

  camera_non_svp_params_info_ = new QLabel(tr(""), this);
  QPalette pal = QPalette(camera_non_svp_params_info_->palette());
  pal.setColor(QPalette::WindowText, QColor(130, 130, 130));
  camera_non_svp_params_info_->setPalette(pal);

  camera_non_svp_params_text_ = new QLineEdit(this);
  camera_non_svp_params_text_->setEnabled(false);

  QGroupBox* box =
      new QGroupBox(tr("Non-Single-View-Point camera model"), this);
  QVBoxLayout* vbox = new QVBoxLayout(box);

  vbox->addWidget(camera_non_svp_model_cb_);
  vbox->addWidget(camera_non_svp_params_info_);
  vbox->addWidget(camera_non_svp_params_text_);
  vbox->addStretch(1);

  box->setLayout(vbox);

  SelectCameraNonSvpModel(camera_non_svp_model_cb_->currentIndex());

  connect(camera_non_svp_model_cb_,
          (void (QComboBox::*)(int)) & QComboBox::currentIndexChanged, this,
          &FeatureExtractionWidget::SelectCameraNonSvpModel);

  return box;
}

QGroupBox* FeatureExtractionWidget::CreateReadPosePriorBox() {
  read_pose_prior_from_csv_rb_ =
      new QRadioButton(tr("Read Pose Prior from CSV"), this);
  read_pose_prior_from_csv_rb_->setChecked(false);

  normalize_tvec_priors_cb_ = new QCheckBox(tr("Normalize Tvec Priors"), this);
  normalize_tvec_priors_cb_->setChecked(true);

  QGroupBox* box = new QGroupBox(tr("Read Pose Prior"), this);

  QVBoxLayout* vbox = new QVBoxLayout(box);
  vbox->addWidget(read_pose_prior_from_csv_rb_);
  vbox->addWidget(normalize_tvec_priors_cb_);
  vbox->addStretch(1);

  box->setLayout(vbox);

  return box;
}

void FeatureExtractionWidget::showEvent(QShowEvent* event) {
  parent_->setDisabled(true);
  ReadOptions();
}

void FeatureExtractionWidget::hideEvent(QHideEvent* event) {
  parent_->setEnabled(true);
  WriteOptions();
}

void FeatureExtractionWidget::ReadOptions() {
  const auto camera_code =
      CameraModelNameToId(options_->image_reader->camera_model);
  for (size_t i = 0; i < camera_model_ids_.size(); ++i) {
    if (camera_model_ids_[i] == camera_code) {
      SelectCameraModel(i);
      camera_model_cb_->setCurrentIndex(i);
      break;
    }
  }
  single_camera_cb_->setChecked(options_->image_reader->single_camera);
  single_camera_per_folder_cb_->setChecked(
      options_->image_reader->single_camera_per_folder);
  camera_params_text_->setText(
      QString::fromStdString(options_->image_reader->camera_params));
}

void FeatureExtractionWidget::WriteOptions() {
  options_->image_reader->camera_model =
      CameraModelIdToName(camera_model_ids_[camera_model_cb_->currentIndex()]);
  options_->image_reader->single_camera = single_camera_cb_->isChecked();
  options_->image_reader->single_camera_per_folder =
      single_camera_per_folder_cb_->isChecked();
  options_->image_reader->camera_params =
      camera_params_text_->text().toUtf8().constData();

  int camera_non_svp_model_id =
      camera_non_svp_model_ids_[camera_non_svp_model_cb_->currentIndex()];
  if (camera_non_svp_model_id != -1) {
    options_->image_reader->camera_non_svp_model =
        CameraNonSvpModelIdToName(camera_non_svp_model_id);
    options_->image_reader->camera_non_svp_params =
        camera_non_svp_params_text_->text().toUtf8().constData();
  } else {
    options_->image_reader->camera_non_svp_model = "NONE";
    options_->image_reader->camera_non_svp_params = "";
  }
  options_->image_reader->read_pose_prior_from_csv =
      read_pose_prior_from_csv_rb_->isChecked();
  options_->image_reader->normalize_tvec_priors =
      normalize_tvec_priors_cb_->isChecked();
}

void FeatureExtractionWidget::SelectCameraModel(const int idx) {
  const int code = camera_model_ids_[idx];
  camera_params_info_->setText(QString::fromStdString(StringPrintf(
                                                        "<small>Parameters: %s</small>", CameraModelParamsInfo(code).c_str())));
}

void FeatureExtractionWidget::SelectCameraNonSvpModel(const int idx) {
  const int code = camera_non_svp_model_ids_[idx];
  if (code != kInvalidCameraNonSvpModelId) {
    camera_non_svp_params_info_->setText(QString::fromStdString(
        StringPrintf("<small>Parameters: %s</small>",
                     CameraNonSvpModelParamsInfo(code).c_str())));
    camera_non_svp_params_text_->setEnabled(true);
  } else {
    camera_non_svp_params_info_->setText(QString::fromStdString(StringPrintf(
        "<small>No parameters, use Single-View-Point camera model</small>")));
    camera_non_svp_params_text_->setEnabled(false);
  }
}

void FeatureExtractionWidget::Extract() {
  // If the custom parameter radiobuttion is not checked, but the
  // parameters textbox contains parameters.
  const auto old_camera_params_text = camera_params_text_->text();
  if (!camera_params_custom_rb_->isChecked()) {
    camera_params_text_->setText("");
  }

  // If the non-SVP model is selected as NONE, but the
  // parameters textbox contains parameters.
  const auto old_camera_non_svp_params_text =
      camera_non_svp_params_text_->text();
  if (camera_non_svp_model_ids_[camera_non_svp_model_cb_->currentIndex()] ==
      -1) {
    camera_non_svp_params_text_->setText("");
  }

  WriteOptions();

  if (!ExistsCameraModelWithName(options_->image_reader->camera_model)) {
    QMessageBox::critical(this, "", tr("Camera model does not exist"));
    return;
  }

  const std::vector<double> camera_params =
      CSVToVector<double>(options_->image_reader->camera_params);
  const auto camera_code =
      CameraModelNameToId(options_->image_reader->camera_model);

  if (camera_params_custom_rb_->isChecked() &&
      !CameraModelVerifyParams(camera_code, camera_params)) {
    QMessageBox::critical(this, "", tr("Invalid camera parameters"));
    return;
  }

  const auto camera_non_svp_model_code =
      options_->image_reader->camera_non_svp_model;
  if (camera_non_svp_model_code != "NONE") {
    if (!ExistsCameraNonSvpModelWithName(camera_non_svp_model_code)) {
      QMessageBox::critical(
          this, "", tr("Non-Single-View-Point camera model does not exist"));
      return;
    }

    const std::vector<double> camera_non_svp_params =
        CSVToVector<double>(options_->image_reader->camera_non_svp_params);
    const int camera_non_svp_model_id =
        CameraNonSvpModelNameToId(camera_non_svp_model_code);
    if (!CameraNonSvpModelVerifyParams(camera_non_svp_model_id,
                                       camera_non_svp_params)) {
      QMessageBox::critical(
          this, "",
          tr("Invalid Non-Single-View-Point camera model parameters"));
      return;
    }
  }
  QWidget* widget =
      static_cast<QScrollArea*>(tab_widget_->currentWidget())->widget();
  static_cast<ExtractionWidget*>(widget)->Run();

  camera_params_text_->setText(old_camera_params_text);
  camera_non_svp_params_text_->setText(old_camera_non_svp_params_text);
}


void FeatureExtractionWidget::LoadCameraParametersFromFile()
{
  const std::string camera_parameters_path =
      QFileDialog::getOpenFileName(this, tr("Select cameras file"), "", tr("Camera file (*.cameras.txt *.yaml)"))
      .toUtf8()
      .constData();

  if(camera_parameters_path.empty()) return;

  // TODO figure this out
#ifdef YAML_CPP_ENABLED
  YAML::Node camerafile = YAML::LoadFile(camera_parameters_path);

#endif

  int dotpos = camera_parameters_path.find('.');
  QString fileEnding = QString::fromStdString(camera_parameters_path.substr(dotpos));
  std::cout << fileEnding.toStdString() << std::endl;

  if(fileEnding == ".yaml") {
    // TODO check if yaml is built
    std::cout << "Reading camera information from .yaml format." << std::endl;

    YAML::Node camerafile = YAML::LoadFile(camera_parameters_path);
    CameraIntrinsics camera_intrinsics(camerafile);

    class Camera camera;
    camera.SetModelId(1);
    camera.SetModelIdFromName(camera_intrinsics.model_);
    camera.SetWidth(camera_intrinsics.width_);
    camera.SetHeight(camera_intrinsics.height_);

    camera.Params().clear();
    for(auto p : camera_intrinsics.parameters_) {
      camera.Params().push_back(p);
    }

    int model_id = colmap::CameraModelNameToId(camera_intrinsics.model_);
    int count_cameras = camera_model_ids_.size();
    int model_id_cb = 0;
    bool found_cb_id = false;
    for(int i=0;i<count_cameras;i++) {
      if(camera_model_ids_[i]==model_id){
        model_id_cb = i;
        found_cb_id = true;
        break;
      }
    }
    if(!found_cb_id) {
      // TODO show error
      return;
    }
    camera_model_cb_->setCurrentIndex(model_id_cb);

    camera_params_text_->clear();
    camera_params_text_->setText(QString::fromStdString(camera_intrinsics.get_parameters_comma_separated()));

    // TODO add non-svp parameters

    CHECK(camera.VerifyParams());

  } else {
    std::cout << "Reading camera information from .cameras.txt format." << std::endl;

    std::ifstream file(camera_parameters_path);
    CHECK(file.is_open()) << camera_parameters_path;

    std::string line;
    std::string item;

    while (std::getline(file, line)) {
      StringTrim(&line);

      if (line.empty() || line[0] == '#') {
        continue;
      }

      std::stringstream line_stream(line);

      class Camera camera;

      // ID
      std::getline(line_stream, item, ' ');

      // MODEL
      std::getline(line_stream, item, ' ');
      camera.SetModelIdFromName(item);
      int model_id = colmap::CameraModelNameToId(item);
      int count_cameras = camera_model_ids_.size();
      int model_id_cb = 0;
      bool found_cb_id = false;
      for(int i=0;i<count_cameras;i++) {
        if(camera_model_ids_[i]==model_id){
          model_id_cb = i;
          found_cb_id = true;
          break;
        }
      }
      if(!found_cb_id) {
        // TODO show error
        return;
      }
      camera_model_cb_->setCurrentIndex(model_id_cb);

      // WIDTH
      std::getline(line_stream, item, ' ');
      camera.SetWidth(std::stoll(item));

      // HEIGHT
      std::getline(line_stream, item, ' ');
      camera.SetHeight(std::stoll(item));

      // PARAMS
      camera.Params().clear();
      camera_params_text_->clear();
      const int num_params = CameraModelNumParams(camera.ModelId());
      for (size_t i = 0; i < num_params; i++) {
        std::getline(line_stream, item, ' ');
        camera.Params().push_back(std::stold(item));
        camera_params_text_->setText(camera_params_text_->text() + QString::fromStdString(item));
        if(i<num_params-1) {
          camera_params_text_->setText(camera_params_text_->text() + ", ");
        }
      }

      CHECK(camera.VerifyParams());


      // NON_SVP_MODEL
      bool moreParamsToCome = false;
      std::string oldLastParam = item;
      std::getline(line_stream, item, ' ');
      if(item!=oldLastParam) {
        moreParamsToCome = true;
      }

      if (moreParamsToCome && item != "NONE") {
        camera.SetNonSvpModelIdFromName(item);
        camera.NonSvpParams().clear();
        while (!line_stream.eof()) {
          std::getline(line_stream, item, ' ');
          camera.NonSvpParams().push_back(std::stold(item));
        }
        CHECK(camera.VerifyNonSvpParams());

      }
    }
}


}


}  // namespace colmap
