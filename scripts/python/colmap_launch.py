#
# Copyright (c) 2018, ETH Zurich and UNC Chapel Hill.
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#     * Redistributions of source code must retain the above copyright
#       notice, this list of conditions and the following disclaimer.
#
#     * Redistributions in binary form must reproduce the above copyright
#       notice, this list of conditions and the following disclaimer in the
#       documentation and/or other materials provided with the distribution.
#
#     * Neither the name of ETH Zurich and UNC Chapel Hill nor the names of
#       its contributors may be used to endorse or promote products derived
#       from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
# Author: Johannes L. Schoenberger (jsch-at-demuc-dot-de)



import sys
import numpy as np
import struct
import argparse
import subprocess
from pathlib import Path
import yaml


class ColmapOptionManager:
    def __init__(self, database_path, image_path):
        self.log_to_stderr = False
        self.random_seed = 0
        self.log_level = 2
        self.database_path = database_path
        self.image_path = image_path
        self.ImageReader = dict()
        self.SiftExtraction = dict()
        self.SiftMatching = dict()
        self.SequentialMatching = dict()
        self.SpatialMatching = dict()
        self.BundleAdjustment = dict()
        self.Mapper = dict()
        self.PatchMatchStereo = dict()
        self.Render = dict()
        self.ExhaustiveMatching = dict()
        self.VocabTreeMatching = dict()
        self.TransitiveMatching = dict()
        self.ImagePairsMatching = dict()
        self.StereoFusion = dict()
        self.PoissonMeshing = dict()
        self.DelaunayMeshing = dict()

        # ImageReader options:
        self.ImageReader["single_camera"] = True
        self.ImageReader["single_camera_per_folder"] = False
        self.ImageReader["existing_camera_id"] = -1
        self.ImageReader["default_focal_length_factor"] = 1.2
        self.ImageReader["mask_path"] = str()
        self.ImageReader["camera_model"] = "SIMPLE_PINHOLE"
        self.ImageReader["camera_params"] = [1.0, 1.0, 1.0]
        self.ImageReader["camera_mask_path"] = str()
        # SiftExtraction options:
        self.SiftExtraction["use_gpu"] = True
        self.SiftExtraction["estimate_affine_shape"] = False
        self.SiftExtraction["upright"] = False
        self.SiftExtraction["domain_size_pooling"] = False
        self.SiftExtraction["num_threads"] = -1
        self.SiftExtraction["max_image_size"] = 3200
        self.SiftExtraction["max_num_features"] = 8192
        self.SiftExtraction["first_octave"] = -1
        self.SiftExtraction["num_octaves"] = 4
        self.SiftExtraction["octave_resolution"] = 3
        self.SiftExtraction["max_num_orientations"] = 2
        self.SiftExtraction["dsp_num_scales"] = 10
        self.SiftExtraction["peak_threshold"] = 0.0066699999999999997
        self.SiftExtraction["edge_threshold"] = 10
        self.SiftExtraction["dsp_min_scale"] = 0.16667000000000001
        self.SiftExtraction["dsp_max_scale"] = 3
        self.SiftExtraction["gpu_index"] = -1
        # SiftMatching options:
        self.SiftMatching["use_gpu"] = True
        self.SiftMatching["cross_check"] = True
        self.SiftMatching["multiple_models"] = False
        self.SiftMatching["guided_matching"] = False
        self.SiftMatching["num_threads"] = -1
        self.SiftMatching["max_num_matches"] = 32768
        self.SiftMatching["max_num_trials"] = 10000
        self.SiftMatching["min_num_inliers"] = 15
        self.SiftMatching["max_ratio"] = 0.80000000000000004
        self.SiftMatching["max_distance"] = 0.69999999999999996
        self.SiftMatching["max_error"] = 4
        self.SiftMatching["confidence"] = 0.999
        self.SiftMatching["min_inlier_ratio"] = 0.25
        self.SiftMatching["gpu_index"] = -1
        # SequentialMatching options:
        self.SequentialMatching["quadratic_overlap"] = True
        self.SequentialMatching["loop_detection"] = False    
        self.SequentialMatching["overlap"] = 10
        self.SequentialMatching["loop_detection_period"] = 10
        self.SequentialMatching["loop_detection_num_images"] = 50
        self.SequentialMatching["loop_detection_num_nearest_neighbors"] = 1
        self.SequentialMatching["loop_detection_num_checks"] = 256
        self.SequentialMatching["loop_detection_num_images_after_verification"] = 0
        self.SequentialMatching["loop_detection_max_num_features"] = -1
        self.SequentialMatching["vocab_tree_path"] = str()
        # SpatialMatching options:
        self.SpatialMatching["is_gps"] = True
        self.SpatialMatching["ignore_z"] = True
        self.SpatialMatching["max_num_neighbors"] = 50
        self.SpatialMatching["max_distance"] = 100
        # BundleAdjustment options:
        self.BundleAdjustment["refine_focal_length"] = False
        self.BundleAdjustment["refine_principal_point"] = False
        self.BundleAdjustment["refine_extra_params"] = False
        self.BundleAdjustment["refine_extrinsics"] = True
        self.BundleAdjustment["max_num_iterations"] = 100
        self.BundleAdjustment["max_linear_solver_iterations"] = 200
        self.BundleAdjustment["function_tolerance"] = 0
        self.BundleAdjustment["gradient_tolerance"] = 0
        self.BundleAdjustment["parameter_tolerance"] = 0
        # Mapper optoins:
        self.Mapper["ignore_watermarks"] = True
        self.Mapper["multiple_models"] = False
        self.Mapper["extract_colors"] = True
        self.Mapper["ba_refine_focal_length"] = False
        self.Mapper["ba_refine_principal_point"] = False
        self.Mapper["ba_refine_extra_params"] = False
        self.Mapper["ba_global_use_pba"] = False
        self.Mapper["fix_existing_images"] = False
        self.Mapper["tri_ignore_two_view_tracks"] = True
        self.Mapper["min_num_matches"] = 15
        self.Mapper["max_num_models"] = 50
        self.Mapper["max_model_overlap"] = 20
        self.Mapper["min_model_size"] = 10
        self.Mapper["init_image_id1"] = -1
        self.Mapper["init_image_id2"] = -1
        self.Mapper["init_num_trials"] = 200
        self.Mapper["num_threads"] = -1
        self.Mapper["ba_min_num_residuals_for_multi_threading"] = 50000
        self.Mapper["ba_local_num_images"] = 6
        self.Mapper["ba_local_max_num_iterations"] = 25
        self.Mapper["ba_global_pba_gpu_index"] = -1
        self.Mapper["ba_global_images_freq"] = 500
        self.Mapper["ba_global_points_freq"] = 250000
        self.Mapper["ba_global_max_num_iterations"] = 50
        self.Mapper["ba_global_max_refinements"] = 5
        self.Mapper["ba_local_max_refinements"] = 2
        self.Mapper["snapshot_images_freq"] = 0
        self.Mapper["init_min_num_inliers"] = 100
        self.Mapper["init_max_reg_trials"] = 2
        self.Mapper["abs_pose_min_num_inliers"] = 30
        self.Mapper["max_reg_trials"] = 3
        self.Mapper["tri_max_transitivity"] = 1
        self.Mapper["tri_complete_max_transitivity"] = 5
        self.Mapper["tri_re_max_trials"] = 1
        self.Mapper["min_focal_length_ratio"] = 0.10000000000000001
        self.Mapper["max_focal_length_ratio"] = 10
        self.Mapper["max_extra_param"] = 1
        self.Mapper["ba_global_images_ratio"] = 1.1000000000000001
        self.Mapper["ba_global_points_ratio"] = 1.1000000000000001
        self.Mapper["ba_global_max_refinement_change"] = 0.00050000000000000001
        self.Mapper["ba_local_max_refinement_change"] = 0.001
        self.Mapper["init_max_error"] = 4
        self.Mapper["init_max_forward_motion"] = 0.94999999999999996
        self.Mapper["init_min_tri_angle"] = 16
        self.Mapper["abs_pose_max_error"] = 12
        self.Mapper["abs_pose_min_inlier_ratio"] = 0.25
        self.Mapper["filter_max_reproj_error"] = 4
        self.Mapper["filter_min_tri_angle"] = 1.5
        self.Mapper["local_ba_min_tri_angle"] = 6
        self.Mapper["tri_create_max_angle_error"] = 2
        self.Mapper["tri_continue_max_angle_error"] = 2
        self.Mapper["tri_merge_max_reproj_error"] = 4
        self.Mapper["tri_complete_max_reproj_error"] = 4
        self.Mapper["tri_re_max_angle_error"] = 5
        self.Mapper["tri_re_min_ratio"] = 0.20000000000000001
        self.Mapper["tri_min_angle"] = 1.5
        self.Mapper["snapshot_path"] = str()
        # PatchMatchStereo options:
        self.PatchMatchStereo["geom_consistency"] = True
        self.PatchMatchStereo["filter"] = True
        self.PatchMatchStereo["write_consistency_graph"] = False
        self.PatchMatchStereo["max_image_size"] = 2000
        self.PatchMatchStereo["window_radius"] = 5
        self.PatchMatchStereo["window_step"] = 1
        self.PatchMatchStereo["num_samples"] = 15
        self.PatchMatchStereo["num_iterations"] = 5
        self.PatchMatchStereo["filter_min_num_consistent"] = 2
        self.PatchMatchStereo["depth_min"] = -1
        self.PatchMatchStereo["depth_max"] = -1
        self.PatchMatchStereo["sigma_spatial"] = -1
        self.PatchMatchStereo["sigma_color"] = 0.20000000298023224
        self.PatchMatchStereo["ncc_sigma"] = 0.60000002384185791
        self.PatchMatchStereo["min_triangulation_angle"] = 1
        self.PatchMatchStereo["incident_angle_sigma"] = 0.89999997615814209
        self.PatchMatchStereo["geom_consistency_regularizer"] = 0.30000001192092896
        self.PatchMatchStereo["geom_consistency_max_cost"] = 3
        self.PatchMatchStereo["filter_min_ncc"] = 0.10000000149011612
        self.PatchMatchStereo["filter_min_triangulation_angle"] = 3
        self.PatchMatchStereo["filter_geom_consistency_max_cost"] = 1
        self.PatchMatchStereo["cache_size"] = 32
        self.PatchMatchStereo["gpu_index"] = -1
        # Render options:
        self.Render["adapt_refresh_rate"] = True
        self.Render["image_connections"] = False
        self.Render["min_track_len"] = 3
        self.Render["refresh_rate"] = 1
        self.Render["projection_type"] = 0
        self.Render["max_error"] = 2
        # ExhaustiveMatching options:
        self.ExhaustiveMatching["block_size"] = 50
        # VocabTreeMatching options:
        self.VocabTreeMatching["num_images"] = 100
        self.VocabTreeMatching["num_nearest_neighbors"] = 5
        self.VocabTreeMatching["num_checks"] = 256
        self.VocabTreeMatching["num_images_after_verification"] = 0
        self.VocabTreeMatching["max_num_features"] = -1
        self.VocabTreeMatching["vocab_tree_path"] = str()
        self.VocabTreeMatching["match_list_path"] = str()
        # TransitiveMatching options:
        self.TransitiveMatching["batch_size"] = 1000
        self.TransitiveMatching["num_iterations"] = 3
        # ImagePairsMatching options:
        self.ImagePairsMatching["block_size"] = 1225
        # Stereo Fusion:
        self.StereoFusion["max_image_size"] = -1
        self.StereoFusion["min_num_pixels"] = 5
        self.StereoFusion["max_num_pixels"] = 10000
        self.StereoFusion["max_traversal_depth"] = 100
        self.StereoFusion["check_num_images"] = 50
        self.StereoFusion["max_reproj_error"] = 2
        self.StereoFusion["max_depth_error"] = 0.0099999997764825821
        self.StereoFusion["max_normal_error"] = 10
        self.StereoFusion["cache_size"] = 32
        # PoissonMeshing options:
        self.PoissonMeshing["depth"] = 13
        self.PoissonMeshing["num_threads"] = -1
        self.PoissonMeshing["point_weight"] = 1
        self.PoissonMeshing["color"] = 32
        self.PoissonMeshing["trim"] = 10
        # DelaunayMeshing options:
        self.DelaunayMeshing["num_threads"] = -1
        self.DelaunayMeshing["max_proj_dist"] = 20
        self.DelaunayMeshing["max_depth_dist"] = 0.050000000000000003
        self.DelaunayMeshing["distance_sigma_factor"] = 1
        self.DelaunayMeshing["quality_regularization"] = 1
        self.DelaunayMeshing["max_side_length_factor"] = 25
        self.DelaunayMeshing["max_side_length_percentile"] = 95

    def all_options(self):
        options = dict()
        options["log_to_stderr"] = self.log_to_stderr
        options["random_seed"] = self.random_seed
        options["log_level"] = self.log_level
        options["database_path"] = self.database_path
        options["log_timage_patho_stderr"] = self.image_path
        # options for all modules
        options["ImageReader"] = self.ImageReader
        options["SiftExtraction"] = self.SiftExtraction
        options["SiftMatching"] = self.SiftMatching
        options["SequentialMatching"] = self.SequentialMatching
        options["SpatialMatching"] = self.SpatialMatching
        options["BundleAdjustment"] = self.BundleAdjustment
        options["Mapper"] = self.Mapper
        options["PatchMatchStereo"] = self.PatchMatchStereo
        options["Render"] = self.Render
        options["ExhaustiveMatching"] = self.ExhaustiveMatching
        options["VocabTreeMatching"] = self.VocabTreeMatching
        options["TransitiveMatching"] = self.TransitiveMatching
        options["ImagePairsMatching"] = self.ImagePairsMatching
        options["StereoFusion"] = self.StereoFusion
        options["PoissonMeshing"] = self.PoissonMeshing
        options["DelaunayMeshing"] = self.DelaunayMeshing
        return options

    def num_options(self):
        ret = 5 + len(self.ImageReader) + len(self.SiftExtraction) + len(self.SiftMatching) + \
            len(self.SequentialMatching) + len(self.SpatialMatching) + len(self.BundleAdjustment) + \
            len(self.Mapper) + len(self.PatchMatchStereo) + len(self.Render) + len(self.ExhaustiveMatching) + \
            len(self.VocabTreeMatching) + len(self.TransitiveMatching) + len(self.ImagePairsMatching) + len(self.StereoFusion) + \
            len(self.PoissonMeshing) + len(self.DelaunayMeshing)
        return ret
    def load_options_from_yaml(self, path):
        with open(path) as f:
            tmp = yaml.load(f, Loader=yaml.FullLoader)
            self.log_to_stderr = tmp["log_to_stderr"]
            self.random_seed = tmp["random_seed"]
            self.log_level = tmp["log_level"]
            self.database_path = tmp["database_path"]
            self.image_path = tmp["image_path"]
            # options for all modules
            self.ImageReader = tmp["ImageReader"]
            self.SiftExtraction = tmp["SiftExtraction"]
            self.SiftMatching = tmp["SiftMatching"]
            self.SequentialMatching = tmp["SequentialMatching"]
            self.SpatialMatching = tmp["SpatialMatching"]
            self.BundleAdjustment = tmp["BundleAdjustment"]
            self.Mapper = tmp["Mapper"]
            self.PatchMatchStereo = tmp["PatchMatchStereo"]
            self.Render = tmp["Render"]
            self.ExhaustiveMatching = tmp["ExhaustiveMatching"]
            self.VocabTreeMatching = tmp["VocabTreeMatching"]
            self.TransitiveMatching = tmp["TransitiveMatching"]
            self.ImagePairsMatching = tmp["ImagePairsMatching"]
            self.StereoFusion = tmp["StereoFusion"]
            self.PoissonMeshing = tmp["PoissonMeshing"]
            self.DelaunayMeshing = tmp["DelaunayMeshing"]
    
    def write_options_to_yaml(self, path):
        with open(path, 'w') as f:
            options = dict()
            options["log_to_stderr"] = self.log_to_stderr
            options["random_seed"] = self.random_seed
            options["log_level"] = self.log_level
            options["database_path"] = self.database_path
            options["image_path"] = self.image_path
            # options for all modules
            options["ImageReader"] = self.ImageReader
            options["SiftExtraction"] = self.SiftExtraction
            options["SiftMatching"] = self.SiftMatching
            options["SequentialMatching"] = self.SequentialMatching
            options["SpatialMatching"] = self.SpatialMatching
            options["BundleAdjustment"] = self.BundleAdjustment
            options["Mapper"] = self.Mapper
            options["PatchMatchStereo"] = self.PatchMatchStereo
            options["Render"] = self.Render
            options["ExhaustiveMatching"] = self.ExhaustiveMatching
            options["VocabTreeMatching"] = self.VocabTreeMatching
            options["TransitiveMatching"] = self.TransitiveMatching
            options["ImagePairsMatching"] = self.ImagePairsMatching
            options["StereoFusion"] = self.StereoFusion
            options["PoissonMeshing"] = self.PoissonMeshing
            options["DelaunayMeshing"] = self.DelaunayMeshing
            yaml.dump(options, f)
    
    def _list2str(lst):
        ret = ""
        for v in lst:
            ret += str(v) + ","
        return ret


        
class Colmap:
    ## constructor
    def __init__(self, colmap_path, working_dir, image_path, quality = "high"):
        self.colmap_path = colmap_path
        self.working_dir = working_dir
        self.database_path = self.working_dir + "/database.db"
        self.project_path = self.working_dir + "/project.ini"
        self.sparse_output_path = self.working_dir + "/sparse"
        self.sparse_output_path_0 = self.working_dir + "/sparse/0"
        self.dense_output_path = self.working_dir + "/dense"
        self.quality = quality
        self.option_manager = ColmapOptionManager(self.database_path, image_path)
    
    # init options
    # some important options for colmap reconstruction are exposed here, other options are default
    def init_options(self,single_camera, camera_model, camera_params):
        self.option_manager.ImageReader["single_camera"] = single_camera
        self.option_manager.ImageReader["camera_model"] = camera_model
        self.option_manager.ImageReader["camera_params"] = camera_params
        

    # colmap options
    def load_options(self, path):
        print("[INFO] loading colmap options from file: ", path)
        self.option_manager.load_options_from_yaml(path)
    
    def write_options(self, path):
        print("[INFO] writing colmap options to file: ", path)
        self.option_manager.write_options_to_yaml(path)

    # execute colmap commands
    def cmd2str(self, cmd):
        ret = ""
        for s in cmd:
            ret = ret + s + " "
        return ret



    ### colmap commands
    def project_generator(self):
        cmd = [
            str(self.colmap_path),
            "project_generator",
            "--random_seed",
            str(self.option_manager.random_seed),
            "--log_to_stderr",
            str(self.option_manager.log_to_stderr),
            "--log_level",
            str(self.option_manager.log_level),
            "--output_path",
            str(self.project_path),
            "--quality",
            str(self.quality)
        ]
        self._exec_cmd(cmd)

    def feature_extractor(self):
        cmd = [
            str(self.colmap_path),
            "feature_extractor",
            "--random_seed",
            str(self.option_manager.random_seed),
            "--log_to_stderr",
            str(self.option_manager.log_to_stderr),
            "--database_path",
            str(self.option_manager.database_path),
            "--image_path",
            str(self.option_manager.image_path),
        ]
        for key in self.option_manager.ImageReader.keys():
            cmd.append("--ImageReader." + key)
            cmd.append(str(self.option_manager.ImageReader[key]).lstrip('[').rstrip(']') )
        for key in self.option_manager.SiftExtraction.keys():
            cmd.append("--SiftExtraction." + key)
            cmd.append(str(self.option_manager.SiftExtraction[key]).lstrip('[').rstrip(']') )
        self._exec_cmd(cmd)

    def exhaustive_matcher(self):
        cmd = [
            str(self.colmap_path),
            "exhaustive_matcher",
            "--random_seed",
            str(self.option_manager.random_seed),
            "--log_to_stderr",
            str(self.option_manager.log_to_stderr),
            "--log_level",
            str(self.option_manager.log_level),
            "--database_path",
            str(self.option_manager.database_path),
        ]
        for key in self.option_manager.SiftMatching.keys():
            cmd.append("--SiftMatching." + key)
            cmd.append(str(self.option_manager.SiftMatching[key]).lstrip('[').rstrip(']') )
        for key in self.option_manager.ExhaustiveMatching.keys():
            cmd.append("--ExhaustiveMatching." + key)
            cmd.append(str(self.option_manager.ExhaustiveMatching[key]).lstrip('[').rstrip(']') )
        self._exec_cmd(cmd)

    def mapper(self):
        Path(self.sparse_output_path).mkdir(exist_ok=True, parents=True)
        cmd = [
            str(self.colmap_path),
            "mapper",
            "--random_seed",
            str(self.option_manager.random_seed),
            "--log_to_stderr",
            str(self.option_manager.log_to_stderr),
            "--log_level",
            str(self.option_manager.log_level),
            "--database_path",
            str(self.option_manager.database_path),
            "--image_path",
            str(self.option_manager.image_path),
            "--output_path",
            str(self.sparse_output_path)
        ]
        for key in self.option_manager.Mapper.keys():
            cmd.append("--Mapper." + key)
            cmd.append(str(self.option_manager.Mapper[key]).lstrip('[').rstrip(']') )
        self._exec_cmd(cmd)

    def image_undistorter(self):
        cmd = [
            str(self.colmap_path),
            "image_undistorter",
            "--random_seed",
            str(self.option_manager.random_seed),
            "--log_to_stderr",
            str(self.option_manager.log_to_stderr),
            "--image_path",
            str(self.option_manager.image_path),
            "--input_path",
            str(self.sparse_output_path_0),
            "--output_path",
            str(self.dense_output_path),
            "--output_type",
            "COLMAP",
            "--max_image_size",
            str(-1)
        ]
        self._exec_cmd(cmd)

    def patch_match_stereo(self):
        cmd = [
            str(self.colmap_path),
            "patch_match_stereo",
            "--random_seed",
            str(self.option_manager.random_seed),
            "--log_to_stderr",
            str(self.option_manager.log_to_stderr),
            "--log_level",
            str(self.option_manager.log_level),
            "--workspace_path",
            str(self.dense_output_path),
            "--workspace_format",
            "COLMAP",
        ]
        for key in self.option_manager.PatchMatchStereo.keys():
            cmd.append("--PatchMatchStereo." + key)
            cmd.append(str(self.option_manager.PatchMatchStereo[key]).lstrip('[').rstrip(']') )
        self._exec_cmd(cmd)

    def stereo_fusion(self):
        cmd = [
            str(self.colmap_path),
            "stereo_fusion",
            "--log_to_stderr",
            str(self.option_manager.log_to_stderr),
            "--log_level",
            str(self.option_manager.log_level),
            "--workspace_path",
            str(self.dense_output_path),
            "--workspace_format",
            "COLMAP",
            "--input_type",
            "geometric",
            "--output_type",
            "PLY",
            "--output_path",
            str(self.dense_output_path + "/fused.ply"),
        ]
        for key in self.option_manager.StereoFusion.keys():
            cmd.append("--StereoFusion." + key)
            cmd.append(str(self.option_manager.StereoFusion[key]).lstrip('[').rstrip(']') )
        self._exec_cmd(cmd)

    def poisson_mesher(self):
        cmd = [
            str(self.colmap_path),
            "poisson_mesher",
            "--random_seed",
            str(self.option_manager.random_seed),
            "--log_to_stderr",
            str(self.option_manager.log_to_stderr),
            "--log_level",
            str(self.option_manager.log_level),
            "--input_path",
            str(self.dense_output_path + "/fused.ply"),
            "--output_path",
            str(self.dense_output_path + "/meshed-poisson.ply")
        ]
        for key in self.option_manager.PoissonMeshing.keys():
            cmd.append("--PoissonMeshing." + key)
            cmd.append(str(self.option_manager.PoissonMeshing[key]).lstrip('[').rstrip(']') )
        self._exec_cmd(cmd)

    def delaunay_mesher(self):
        cmd = [
            str(self.colmap_path),
            "delaunay_mesher",
            "--random_seed",
            str(self.option_manager.random_seed),
            "--log_to_stderr",
            str(self.option_manager.log_to_stderr),
            "--log_level",
            str(self.option_manager.log_level),
            "--input_path",
            str(self.dense_output_path),
            "--input_type",
            "dense",
            "--output_path",
            str(self.dense_output_path + "/meshed-delaunay.ply")
        ]
        for key in self.option_manager.DelaunayMeshing.keys():
            cmd.append("--DelaunayMeshing." + key)
            cmd.append(str(self.option_manager.DelaunayMeshing[key]).lstrip('[').rstrip(']') )
        
        self._exec_cmd(cmd)

    
    ### interface for reconstruction
    
    def sparse_reconstruction(self, matcher = "EXHAUSTIVE"):
        print("[INFO] ###### COLMAP Sparse Reconstruction ######")
        self.feature_extractor()
        if matcher == "EXHAUSTIVE":
            self.exhaustive_matcher()
        else:
            raise Exception("unsupported feature matcher")
        self.mapper()

    def dense_reconstruction(self, mesher = "POISSON"):
        print("[INFO] ###### COLMAP Dense Reconstruction ######")
        self.image_undistorter()
        self.patch_match_stereo()
        self.stereo_fusion()
        if mesher == "POISSON":
            self.poisson_mesher()
        elif mesher == "DELAUNAY":
            self.delaunay_mesher()
        else:
            raise Exception("unsupported mesher")

    def full_reconstruction(self, matcher = "EXHAUSTIVE", mesher = "POISSON"):
        print("[INFO] ###### COLMAP Full Reconstruction ######")
        self.sparse_reconstruction(matcher = matcher)
        self.dense_reconstruction(mesher = mesher)

    ### private methods:
    def _exec_cmd(self, cmd):
        print("[INFO] running: " + self.cmd2str(cmd))
        subprocess.run(cmd)


if __name__ == "__main__":
    print("colmap_launcher")
