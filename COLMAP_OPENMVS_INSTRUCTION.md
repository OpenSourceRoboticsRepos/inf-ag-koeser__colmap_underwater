Instruction for COLMAP-OpenMVS 3D Reconstruction for Anton / Luise AUV datasets
======

Before we start
--------
As an example, the folder structure of a Anton / Luise dataset looks like this:

```
-- bags
-- mission_file
-- scientific
    -- 2022-10-27_AL583_0078_GMR_PFM-109_AUV_GIRONA-500-LUISE_Mission-258_GMR_CAM-78_Photo_CoraMo-Kamera-System_Piefke
        -- intermediate
        -- products
        -- protocol
        -- raw
            -- (Here are the camera images)
    -- 2022-10-27_AL583_0078_GMR_PFM-109_AUV_GIRONA-500-LUISE_Mission-258_GMR_ENV-334_CTD_Sea-Bird-SBE-49-FastCAT
    -- 2022-10-27_AL583_0078_GMR_PFM-109_AUV_GIRONA-500-LUISE_Mission-258_Magnetometer_Sensys-MX3DUW
    -- 2022-10-27_AL583_0078_GMR_PFM-109_AUV_GIRONA-500-LUISE_Mission-258_Navigation
        -- processed
        -- products
        -- protocol
        -- raw
            -- Luise-258_nav-raw.csv (Here, this is the raw navigation file)
    -- 2022-10-27_AL583_0078_GMR_PFM-109_AUV_GIRONA-500-LUISE_Mission-258_Protocol
-- sensor_positions
```

Before I start the reconstruction, I usually like to create a new directory called `reconstruction` and copy the images and the raw navigation file into this directory. Therefore I do this:

``` bash
mkdir reconstruction
cp -r scientific/2022-10-27_AL583_0078_GMR_PFM-109_AUV_GIRONA-500-LUISE_Mission-258_GMR_CAM-78_Photo_CoraMo-Kamera-System_Piefke/raw reconstruction/
mv reconstruction/raw reconstruction/images
cp scientific/2022-10-27_AL583_0078_GMR_PFM-109_AUV_GIRONA-500-LUISE_Mission-258_Navigation/raw/Luise-258_nav-raw.csv reconstruction/
```

Now, in the `reconstruction` directory, we have:
```
-- images/
-- Luise-258_nav-raw.csv
```

Extract pose priors from the navigation
---------------------------------------


Go to the `COLMAP` repository and run `process_raw_nav.py` by providing the path to the input images and the path to the navigation file. See the `--help` of `process_raw_nav.py`:

```
python3 process_raw_nav.py --help
usage: process_raw_nav.py [-h] -i IMAGE_PATH -n NAVIGTATION_PATH -o OUTPUT_PATH

options:
  -h, --help            show this help message and exit
  -i IMAGE_PATH, --image_path IMAGE_PATH
                        path to the image directory
  -n NAVIGTATION_PATH, --navigtation_path NAVIGTATION_PATH
                        path to the raw navigation data
  -o OUTPUT_PATH, --output_path OUTPUT_PATH
                        path to the output directory
```

In this example, I do:

``` python
cd ~/colmap/scripts/python
python3 process_raw_nav.py \
    --image_path ~/path/to/my/dataset/reconstruction/images \
    --navigation_path ~/path/to/my/dataset/reconstruction/Luise-258_nav-raw.csv \
    --output_path ~/path/to/my/dataset/reconstruction/pose_priors
```

COLMAP-OpenMVS 3D reconstruction:
-----------------------------------

Next, we use the script from ~/colmap/scripts/python/colmap_openmvs.py to create a 3D reconstruction out of it. This script includes 3 main process steps:
- [Optional] OMV CUDA-bsaed median color normalization.
- COLMAP sparse 3D reconstruction.
- OpenMVS dense 3D reconstruction.

```
python3 colmap_openmvs.py --help

options:
  -h, --help            show this help message and exit

general:
  -i IMAGE_PATH, --image_path IMAGE_PATH
                        path to images
  -o OUTPUT_PATH, --output_path OUTPUT_PATH
                        path to output directory
  -e EXP_NAME, --exp_name EXP_NAME
                        experiment name
  --gpu_index GPU_INDEX
                        GPU index (-1 for automatic, > 0 to select a specific GPU device)
  --skip_color_normalization
                        skip OMV color normalization
  --skip_features       skip feature detection and feature matching
  --skip_sparse         skip COLMAP sparse reconstruction
  --skip_dense          skip OpenMVS dense reconstruction

OMV CUDA Color Normalization:
  --normalize_color     normalize color of the given images using OMV cudaStandaloneStream
  --color_norm_red COLOR_NORM_RED
                        color normalization factor for R value
  --color_norm_green COLOR_NORM_GREEN
                        color normalization factor for G value
  --color_norm_blue COLOR_NORM_BLUE
                        color normalization factor for B value

COLMAP Sparse Reconstruction:
  --camera_model {SIMPLE_PINHOLE,PINHOLE,SIMPLE_RADIAL,RADIAL,OPENCV,OPENCV_FISHEYE,FULL_OPENCV,FOV,SIMPLE_RADIAL_FISHEYE,RADIAL_FISHEYE,THIN_PRISM_FISHEYE,OPENCV_3RADIAL,METASHAPE_FISHEYE}
                        camera model for sparse reconstruction
  --camera_params CAMERA_PARAMS
                        camera intrinsic parameters specified as a list of commma-separated parameters
  --use_domain_size_pooling
                        whether to use domain size pooling in feature extraction. (This helps to increase number of features, however it runs on CPU, so it is slow)
  --fix_intrin          Fix the input intrinsic parameters in the reconstruction
  --ba_local_num_images BA_LOCAL_NUM_IMAGES
                        the number of images to optimize in local bundle adjustment
  --ba_local_max_num_iterations BA_LOCAL_MAX_NUM_ITERATIONS
                        the maximum number of local bundle adjustment iterations
  --ba_local_max_refinements BA_LOCAL_MAX_REFINEMENTS
                        maximum refinements for local bundle adjustment
  --ba_global_max_num_iterations BA_GLOBAL_MAX_NUM_ITERATIONS
                        the maximum number of global bundle adjustment iterations
  --pose_prior_path POSE_PRIOR_PATH
                        path to pose priors
  --T_camera_to_prior T_CAMERA_TO_PRIOR
                        Transform from camera to prior if using pose prior in reconstruction
  --not-use_global_pose_prior_std BA_USE_GLOBAL_POSE_PRIOR_STD
                        Wheter to use global pose prior weight in bundle adjustment
  --ba_pose_prior_std BA_POSE_PRIOR_STD
                        Pose prior standard deviation when using pose prior constraint in bundle adjustment. First 3 components: standard deviation of 3D rotation,
                        Last 3 components: standard deviation of translation in [meter]
  --ba_refine_camera_to_prior
                        whether to optimize T_camera_to_prior during bundle adjustment
  --ba_refine_all_after_num_images BA_REFINE_ALL_AFTER_NUM_IMAGES
                        refine all parameters after registering some number of images
  --write_snapshot      For every [snapshot_images_freq] it will write out a snapshot of the current reconstruction, useful feature for debugging
  --snapshot_images_freq SNAPSHOT_IMAGES_FREQ

OpenMVS Dense Reconstruction:
  --split_model         whether to split the model into smaller chunks and reconstruct them one by one
  --split_type {tiles, extent, parts}
                        how to split the model?
  --split_params SPLIT_PARAMS
                        params to split the model
  --dense_resolution_level DENSE_RESOLUTION_LEVEL
                        how many times to scale down the images for mesh texturing
  --dense_max_resolution DENSE_MAX_RESOLUTION
                        maximum image resolution
  --dense_min_resolution DENSE_MIN_RESOLUTION
                        mininum image resolution
  --decimate DECIMATE   decimate factor in range [0..1] to be applied to the reconstructed surface. (1 - disabled)
  --max_face_area MAX_FACE_AREA
                        in mesh refinement, maximum face area projected in any pair of images that is not subdivided (0 - disabled)

```

In this example, we use the script like this:

```python
python3 colmap_openmvs.py \
    --image_path ~/path/to/my/dataset/images \
    --output_path ~/path/to/my/dataset/result \
    --exp_name final_run \
    --normalize_color \
    --camera_model METASHAPE_FISHEYE \
    --camera_params "2242.258529, 2242.671438, 2050.501113, 1491.307247, -0.019772, -0.011354, 0.015716, -0.008371, 0.000400, -0.000425" \
    --fix_intrin \
    --pose_prior_path ~/path/to/my/dataset/pose_priors \
    --T_camera_to_prior "0.711987, -0.00218027, -0.00757204, 0.702149, 0.347714, 0.0330715, -0.529309" \
    --ba_pose_prior_std "0.01, 0.01, 0.01, 0.01, 0.01, 0.01" \
    --write_snapshot \
    --snapshot_images_freq 500 \
    --split_model \
    --split_params "10, 10, 1" \
    --dense_resolution_level 2 \
    --dense_max_resolution 800 \
    --decimate 0.9 \
```

### Some more explanations to the script:

- Since Anton / Luise has navigation and we would like to use the navigation in the reconstruction process. Therefore, we need to specify the path to the pose_priors with this option `--pose_prior_path`. Pose priors are obtained from the previous step by `process_raw_nav.py`. If there is no navigation data for your dataset, e.g. GoPro images. Then, this is ignored.
- If we use navigation data in the reconstruction, then we need to also specify `--T_camera_to_prior` which is the relative transformation from the `camera` coordinate frame to the `prior` coordinate frame. Here, `prior` frame refers to the robot's central frame e.g. vehicle body, navigation sensor, etc. If empty, the transformation is identity, meaning the `prior` frame is the same as the `camera` frame. The format of the string is given by: `QW, QX, QY, QZ, TX, TY, TZ`.  Where the first 4 components are the quaternion and the last 3 components are the translation.

- `--ba_pose_prior_std` gives the standard deviation of the pose priors. The first 3 components are for the rotation and the last 3 components are for the translation (in meters). This also weighs the importance of navigation data in the reconstruction process.

- `--normalized_color` allows you to first use OMV's CUDA median color normalization tool to undo the lighting effect. 

- `--write_snapshot` allows you to write out the intermediate reconstruction result for every `--snapshot_images_freq`. This is useful for debugging/inspecting the reconstruction. 
- For OpenMVS dense reconstruction, we use `--split_model` and `--split_params "10, 10, 1"` because if the dataset is too huge, say (more than 3000 images), we have no sufficient amount of memory for dense-depths fusion or mesh processing. Then, it is recommended to split the reconstruction into multiple chunks and do dense reconstruction for every small chunk. `--split_params "10, 10, 1"` means that we split the input model into 10x10 chunks in `X` and `Y` direction, and 1 chunk in `Z` direction
- `--decimate` is a factor to simplify the reconstructed mesh, lower means more simplified. `0.9` is a recommended number for this dataset.
- This script also gives you the possibility to execute only some of the steps. For instance, if you have a sparse reconstruction already and you only want to run OpenMVS for the dense reconstruction, then you can simply specify `--skip_sparse`. (But this will check if there is a `sparse` reconstruction existing at `~/path/to/my/dataset/reconstruction/exp_name/sparse/0`). Similarly, if you only want to run sparse reconstruction, then you can specify `--skip_dense`. Or, if you have done color normalization in your previous runs, you don't want to repeat the color normalization step, then you can say `--normalize_color` and `--skip_color_normalization`. 

Finally
-------
After everything is finished, you should see something like this in the output directory:
```
-- database.db
-- experiment_name
    -- sparse
        -- 0
            -- cameras.bin
            -- images.bin
            -- points3D.bin
            -- project.ini
    -- dense
        -- a list of chunks
        -- a list of textured mesh models (.obj, .mtl, .jpg)

    -- cmds.log (A log file records all the commands used to generate the above results)
```