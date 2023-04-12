import os
import sys
import subprocess
import argparse
import shutil
import imageio.v3 as imageio
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Optional, List

CAMERA_MODELS = ["SIMPLE_PINHOLE", "PINHOLE", "SIMPLE_RADIAL", "RADIAL", "OPENCV", "OPENCV_FISHEYE", "FULL_OPENCV", "FOV", "SIMPLE_RADIAL_FISHEYE", "RADIAL_FISHEYE", "THIN_PRISM_FISHEYE", "OPENCV_3RADIAL", "METASHAPE_FISHEYE"]

def print_heading1(heading):
    print()
    print("=" * 78)
    print(heading)
    print("=" * 78)
    print()


def print_heading2(heading):
    print()
    print(heading)
    print("-" * min(len(heading), 78))

def whereis(file):
    if sys.platform.startswith("win"):
            cmd = "where"
    else:
        cmd = "which"
    try:
        ret = subprocess.run([cmd, file],
                             stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT,
                             check=True)
        return os.path.split(ret.stdout.decode())[0]
    except subprocess.CalledProcessError:
        return None

def exec_cmd(cmd):
    print_heading2(" ".join(cmd))
    try:
        proc = subprocess.Popen(cmd)
        proc.wait()
        return proc.returncode
    except KeyboardInterrupt:
        sys.exit('\r\nProcess canceled by user, all files remains')

def get_recursive_file_list(path: Path):
    lst = []
    for p in path.rglob("*"):
        if p.is_file():
            lst.append(p)
    return lst

def create_omv_camera_xml(w: int, h: int, output_path: str):
    proj =  ET.Element("Projection")
    proj.set("Version", f"{0.1}")

    proj_params = ET.SubElement(proj, "ProjectionParametersPerspective")
    proj_params.set("Version", f"{0.1}")
    proj_params.set("Focallength", f"{0.5 * float(w)}")
    proj_params.set("Skew", f"{0.0}")

    proj_params_base = ET.SubElement(proj_params, "ProjectionParametersBase")
    proj_params_base.set("Version", f"{0.2}")

    distortion = ET.SubElement(proj_params, "Distortion")
    distortion.set("k1", f"{0.0}")
    distortion.set("k2", f"{0.0}")
    distortion.set("p1", f"{0.0}")
    distortion.set("p2", f"{0.0}")
    distortion.set("Type", "DISTYPE_DEF")

    child = ET.SubElement(proj_params_base, "Identifier")
    child.set("val", "")
    child = ET.SubElement(proj_params_base, "VideoSourceType")
    child.set("val", "")
    child = ET.SubElement(proj_params_base, "ImageSize")
    child.set("width", f"{w}")
    child.set("height", f"{h}")
    child = ET.SubElement(proj_params_base, "PrincipalPoint")
    child.set("x", f"{0.5 * float(w)}")
    child.set("y", f"{0.5 * float(h)}")
    child = ET.SubElement(proj_params_base, "AspectRatio")
    child.set("val", f"{1.0}")
    child = ET.SubElement(proj_params_base, "Rotation")
    child.text = "0 0 0 1 "
    child = ET.SubElement(proj_params_base, "RMatrix")
    child.text = "1 0 0 0 1 0 0 0 1 "
    child = ET.SubElement(proj_params_base, "Center")
    child.set("x", f"{0.0}")
    child.set("y", f"{0.0}")
    child.set("z", f"{0.0}")
    
    ET.ElementTree(proj).write(output_path)
    return

def parse_args():
    # General arguments
    parser = argparse.ArgumentParser()
    group = parser.add_argument_group("general")
    group.add_argument("-i", "--image_path",
                        help="path to images", type=str, required=True)
    group.add_argument("-o", "--output_path",
                       help="path to output directory", type=str, required=True)
    group.add_argument("-e", "--exp_name",
                       help="experiment name", type=str, default="result")
    
    # Run OMV's cudaStandaloneStream color normalization tool
    group = parser.add_argument_group("OMV CUDA color normalization")
    group.add_argument("--normalize_color", 
                       help="normalize color of the given images using OMV cudaStandaloneStream", action="store_true", default=False)
    group.add_argument("--color_norm_red", 
                       help="Color normalization factor for R value", type=int, default=138)
    group.add_argument("--color_norm_green",
                       help="Color normalization factor for G value", type=int, default=106)
    group.add_argument("--color_norm_blue",
                       help="Color normalization factor for B value", type=int, default=50)

    # Run COLMAP Sparse reconstruction    
    group = parser.add_argument_group("COLMAP Sparse reconstruction")
    group.add_argument("--camera_model", 
                       help="camera model for sparse reconstruction", choices=CAMERA_MODELS, default="METASHAPE_FISHEYE")
    group.add_argument("--camera_params",
                       help="camera intrinsic parameters", nargs='+', type=float)
    group.add_argument("--pose_prior_path", 
                       help="path to pose priors", type=str, default='')
    group.add_argument("--T_camera_to_prior",
                       help="Transform from camera to prior if using pose prior in reconstruction",
                       nargs='+', type=float, default=[1, 0, 0, 0, 0, 0, 0])
    args = parser.parse_args()
    return args

class COLMAPOpenMVSPipeline:
    """Run COLMAP-OpenMVS pipeline
    """
    def __init__(self, args):
        # Find executables
        self.colmap_bin = whereis("colmap")
        self.openmvs_bin = whereis("ReconstructMesh")
        self.omv_bin = whereis("cudaStandaloneStream")

        # General options
        self.image_path: Path = Path(args.image_path)
        self.exp_name: str = args.exp_name
        self.output_path: Path = Path(args.output_path) / args.exp_name
        
        # Color normalization options
        self.normalize_color: bool = args.normalize_color
        self.color_norm_red: int = args.color_norm_red
        self.color_norm_green: int = args.color_norm_green
        self.color_norm_blue: int = args.color_norm_blue
        if args.normalize_color:
            self.image_path_color_norm = self.image_path.parent / str(self.image_path.stem + "_color_norm")

        # COLMAP Sparse reconstruction options
        self.camera_model: str = args.camera_model
        self.known_intrin: bool = False if args.camera_params is None else True
        self.camera_params: List = args.camera_params
        
        self.use_pose_prior = False if args.pose_prior_path == "" else True
        self.pose_prior_path: str = args.pose_prior_path
        self.T_c2p: List = args.T_camera_to_prior 

    def launch(self):
        if self.normalize_color:
            self._run_color_normalize()

    def _run_color_normalize(self):
        self.image_path_color_norm.mkdir(parents=True, exist_ok=True)
        # create a list of images
        image_paths = get_recursive_file_list(self.image_path)
        image_paths = sorted(image_paths)
        _tmp_file = self.image_path / "_tmp_image.lst"

        with open(_tmp_file, 'w') as file:
            for p in image_paths:
                file.write(p.as_posix() + "\n")

        # Read the first image to obtain the image size
        img = imageio.imread(image_paths[0])
        H, W, _ = img.shape

        _tmp_cam_file = self.image_path / "_tmp_camera.xml"
        create_omv_camera_xml(W, H, _tmp_cam_file)
        
        print(f"executing cuda cammand")
        # cmds = [os.path.join(self.omv_bin, "cudaStandaloneStream"),
        #          "--SourceImageList", _tmp_file.as_posix(), 
        #          "--OutputDir", self.image_color_norm_path.as_posix() + "/",
        #          "--Red", f"{self.color_norm_red}", 
        #          "--Green", f"{self.color_norm_green}", 
        #          "--Blue", f"{self.color_norm_blue}",
        #          "--SourceCam",
        #          "/media/mshe/DATA1/mshe/MyFile/GEOMAR/projects/omv_src/colmap-project/dataset/new_auv_sets/Luise_258/reconstruction_subset/camera.xml",
        #          "--WarpedCam",
        #          "/media/mshe/DATA1/mshe/MyFile/GEOMAR/projects/omv_src/colmap-project/dataset/new_auv_sets/Luise_258/reconstruction_subset/camera.xml"]
        # exec_cmd(cmds)

        _tmp_file.unlink()
        _tmp_cam_file.unlink()

        # Rename and re-arrange resulting images such that they have the same file structure as the original images.
        image_names_color_norm = get_recursive_file_list(self.image_path_color_norm)
        sorted(image_names_color_norm)

        for p in image_names_color_norm:
            p.replace(p.with_name(p.name.replace("_result", "")))
            
        print(f"There are {len(image_paths)} images and {len(image_names_color_norm)} left after color normalization")
    
        image_names_color_norm = [item.name for item in image_names_color_norm]    
        diff = [item for item in image_paths if item.name not in image_names_color_norm]

        for di in diff:
            print(di)



def main():
    args = parse_args()
    
    pipeline = COLMAPOpenMVSPipeline(args)
    pipeline.launch()

if __name__ == "__main__":
    main()
