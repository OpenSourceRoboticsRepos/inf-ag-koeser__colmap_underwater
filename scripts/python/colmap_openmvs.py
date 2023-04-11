import os
import sys
import glob
import subprocess
import shutil
import argparse
from copy import deepcopy
from pathlib import Path
from read_write_model import detect_model_format
"""
This script is for an easy use of OpenMVS dense multi-view stereo after COLMAP structure-from-motion.

Pre-defined tasks with task ID:
TASK ID -- TASK -- COMMAND
0. Image undistortion                   colmap image_undistorter
1. Convert COLMAP to OpenMVS            InterfaceCOLMAP
2. Dense stereo                         DensifyPointCloud
3. Reconstruct mesh                     ReconstructMesh
4. Refine mesh                          RefineMesh
5. Texture mesh                         TextureMesh
"""


class ColmapOpenMVSPipeline:
    def __init__(self, args):
        self.args = args
        self.colmap_bin = self._whereis("colmap")
        self.openmvs_bin = self._whereis("ReconstructMesh")
        self.cmds = dict()
        self.ids_to_cmds = dict()
        self._init_cmds()
        self.chunks = []
        self.tasks = []
        if not isinstance(self.args.tasks, list):
            self.tasks = [0, 1, 2, 3, 4, 5]
        else:
            self.tasks = self.args.tasks

    def launch(self):
        print_heading1("OpenMVS dense reconstruction from COLMAP")

        os.makedirs(self.args.output_path, exist_ok=True)

        # Run model splitter.
        if self.args.split_model:
            print_heading1("Running model splitter")
            ret = self.run_model_splitter()
            if ret != 0:
                print_heading2(
                    str("ERROR: Terminated when splitting the input model"))
                return
        else:
            have_chunks = len(
                glob.glob(self.args.output_path + "/*/", recursive=False)) != 0
            if not have_chunks:
                Path(os.path.join(self.args.output_path,
                                  "0")).mkdir(exist_ok=True)

        if not isinstance(self.args.chunks, list):
            self.chunks = glob.glob(self.args.output_path + "/*/",
                                    recursive=False)
        else:
            for chunk in self.args.chunks:
                self.chunks.append(
                    os.path.join(self.args.output_path, str(chunk)))

        chunk_ids = []
        mvs_paths = []

        for chunk in self.chunks:
            chunk_ids.append(os.path.dirname(chunk).split('/')[-1])
            mvs_path = os.path.join(chunk, "mvs")
            Path(mvs_path).mkdir(exist_ok=True)
            mvs_paths.append(mvs_path)

        for task_id in self.tasks:
            if task_id == 0:
                # Run image undistorter.
                for i, chunk in enumerate(self.chunks):
                    print_heading1(
                        str("Running " + self.ids_to_cmds[task_id] +
                            " for chunk " + chunk_ids[i]))
                    ret = self.run_image_undistorter(input_chunk=chunk,
                                                     output_path=os.path.join(
                                                         mvs_paths[i],
                                                         "undistortion"))
                    if ret != 0:
                        print_heading2("ERROR: Terminated at running " +
                                       self.ids_to_cmds[task_id] +
                                       " for chunk " + chunk_ids[i])
                        return

            elif task_id == 1:
                # Run InterfaceCOLMAP.
                for i, chunk in enumerate(self.chunks):
                    print_heading1(
                        str("Running " + self.ids_to_cmds[task_id] +
                            " for chunk " + chunk_ids[i]))
                    ret = self.run_interface_colmap(
                        input_path=os.path.join(mvs_paths[i], "undistortion"),
                        output_path=os.path.join(mvs_paths[i], "scene.mvs"))

            elif task_id == 2:
                # Run DensifyPointCloud.
                for i, chunk in enumerate(self.chunks):
                    print_heading1(
                        str("Running " + self.ids_to_cmds[task_id] +
                            " for chunk " + chunk_ids[i]))
                    ret = self.run_densify_pointcloud(
                        working_folder=mvs_paths[i])

            elif task_id == 3:
                # Run ReconstructMesh.
                for i, chunk in enumerate(self.chunks):
                    print_heading1(
                        str("Running " + self.ids_to_cmds[task_id] +
                            " for chunk " + chunk_ids[i]))
                    ret = self.run_reconstruct_mesh(
                        working_folder=mvs_paths[i])

            elif task_id == 4 and self.args.refine_mesh:
                # Run RefineMesh.
                if self.args.refine_mesh:
                    for i, chunk in enumerate(self.chunks):
                        print_heading1(
                            str("Running RefineMesh for chunk " +
                                chunk_ids[i]))
                        ret = self.run_refine_mesh(working_folder=mvs_paths[i])

            elif task_id == 5:
                # Run TextureMesh.
                for i, chunk in enumerate(self.chunks):
                    print_heading1(
                        str("Running TextureMesh for chunk " + chunk_ids[i]))
                    ret = self.run_texture_mesh(chunk_id=chunk_ids[i],
                                                working_folder=mvs_paths[i])

        for i, chunk in enumerate(self.chunks):
            self.move_mesh(mvs_paths[i], chunk_id=chunk_ids[i])

        print_heading2("Finished")
        return

    def run_model_splitter(self):
        assert ("model_splitter" in self.cmds)
        return self._exec_cmd(self.cmds["model_splitter"])

    def run_image_undistorter(self, input_chunk, output_path):
        assert ("image_undistorter" in self.cmds)
        have_model = detect_model_format(
            input_chunk, ".txt") or detect_model_format(input_chunk, ".bin")
        input_path = input_chunk if have_model else self.args.input_path
        cmd = deepcopy(self.cmds["image_undistorter"])
        cmd += ["--input_path", input_path, "--output_path", output_path]
        return self._exec_cmd(cmd)

    def run_interface_colmap(self, input_path, output_path):
        assert ("InterfaceCOLMAP" in self.cmds)
        cmd = deepcopy(self.cmds["InterfaceCOLMAP"])
        cmd += ["--input-file", input_path, "--output-file", output_path]
        return self._exec_cmd(cmd)

    def run_densify_pointcloud(self, working_folder):
        assert ("DensifyPointCloud" in self.cmds)
        if not os.path.exists(os.path.join(working_folder, "scene.mvs")):
            return -1
        cmd = deepcopy(self.cmds["DensifyPointCloud"])
        cmd += ["--working-folder", working_folder]
        return self._exec_cmd(cmd)

    def run_reconstruct_mesh(self, working_folder):
        assert ("ReconstructMesh" in self.cmds)
        if not os.path.exists(os.path.join(working_folder, "dense.mvs")):
            return -1
        cmd = deepcopy(self.cmds["ReconstructMesh"])
        cmd += ["--working-folder", working_folder]
        return self._exec_cmd(cmd)

    def run_refine_mesh(self, working_folder):
        assert ("RefineMesh" in self.cmds)
        if not os.path.exists(os.path.join(working_folder, "mesh.mvs")):
            return -1
        cmd = deepcopy(self.cmds["RefineMesh"])
        cmd += ["--working-folder", working_folder]
        return self._exec_cmd(cmd)

    def run_texture_mesh(self, chunk_id, working_folder):
        assert ("TextureMesh" in self.cmds)
        input_file = "mesh_refine.mvs" if self.args.refine_mesh else "mesh.mvs"
        if not os.path.exists(os.path.join(working_folder, input_file)):
            return -1
        postfix = "_chunk_" + chunk_id
        output_file = "mesh_refine_texture" + postfix + ".mvs" if self.args.refine_mesh else "mesh_texture" + postfix + ".mvs"
        cmd = deepcopy(self.cmds["TextureMesh"])
        cmd += [
            "--input-file", input_file, "--working-folder", working_folder,
            "--output-file", output_file
        ]
        return self._exec_cmd(cmd)

    def move_mesh(self, input_path, chunk_id):
        prefix = "mesh" if not self.args.refine_mesh else "mesh_refine"
        postfix = "_chunk_" + chunk_id
        if self.args.export_type == "obj":
            mesh_path = prefix + "_texture" + postfix + ".obj"
            texture_path = prefix + "_texture" + postfix + "_material_0_map_Kd" + ".jpg"
            material_path = prefix + "_texture" + postfix + ".mtl"
            if (not os.path.exists(os.path.join(input_path, mesh_path)) or
                    not os.path.exists(os.path.join(input_path, texture_path))
                    or not os.path.exists(
                        os.path.join(input_path, material_path))):
                return
            shutil.move(os.path.join(input_path, mesh_path),
                        os.path.join(self.args.output_path, mesh_path))
            shutil.move(os.path.join(input_path, texture_path),
                        os.path.join(self.args.output_path, texture_path))
            shutil.move(os.path.join(input_path, material_path),
                        os.path.join(self.args.output_path, material_path))
        elif self.args.export_type == "glb":
            mesh_path = prefix + "_texture" + postfix + ".glb"
            texture_path = prefix + "_texture" + postfix + ".png"
            if (not os.path.exists(os.path.join(input_path, mesh_path))
                    or not os.path.exists(
                        os.path.join(input_path, texture_path))):
                return
            shutil.move(os.path.join(input_path, mesh_path),
                        os.path.join(self.args.output_path, mesh_path))
            shutil.move(os.path.join(input_path, texture_path),
                        os.path.join(self.args.output_path, texture_path))
        elif self.args.export_type == "ply":
            mesh_path = prefix + "_texture" + postfix + ".ply"
            texture_path = prefix + "_texture" + postfix + ".png"
            if (not os.path.exists(os.path.join(input_path, mesh_path))
                    or not os.path.exists(
                        os.path.join(input_path, texture_path))):
                return
            shutil.move(os.path.join(input_path, mesh_path),
                        os.path.join(self.args.output_path, mesh_path))
            shutil.move(os.path.join(input_path, texture_path),
                        os.path.join(self.args.output_path, texture_path))
        else:
            print("ERROR: Unsupported mesh type")
        return

    def _exec_cmd(self, cmd):
        print_heading2(" ".join(cmd))
        try:
            proc = subprocess.Popen(cmd)
            proc.wait()
            return proc.returncode
        except KeyboardInterrupt:
            sys.exit('\r\nProcess canceled by user, all files remains')

    def _whereis(self, file):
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

    def _init_cmds(self):
        # Model splitter.
        self.cmds["model_splitter"] = [
            os.path.join(self.colmap_bin, "colmap"), "model_splitter",
            "--input_path", self.args.input_path, "--output_path",
            self.args.output_path, "--split_type", self.args.split_type,
            "--split_params", self.args.split_params, "--num_threads",
            str(self.args.num_threads), "--overlap_ratio",
            str(self.args.overlap_ratio)
        ]

        # Image undistorter.
        self.cmds["image_undistorter"] = [
            os.path.join(self.colmap_bin, "colmap"), "image_undistorter",
            "--image_path", self.args.image_path
        ]
        self.ids_to_cmds[0] = "image_undistorter"

        # InterfaceCOLMAP.
        self.cmds["InterfaceCOLMAP"] = [
            os.path.join(self.openmvs_bin, "InterfaceCOLMAP"),
        ]
        self.ids_to_cmds[1] = "InterfaceCOLMAP"

        # DensifyPointCloud.
        self.cmds["DensifyPointCloud"] = [
            os.path.join(self.openmvs_bin,
                         "DensifyPointCloud"), "scene.mvs", "--max-threads",
            "0" if self.args.num_threads == -1 else str(self.args.num_threads),
            "--max-resolution",
            str(self.args.max_resolution), "--min-resolution",
            str(self.args.min_resolution), "--output-file", "dense.mvs"
        ]
        self.ids_to_cmds[2] = "DensifyPointCloud"

        # ReconstructMesh.
        self.cmds["ReconstructMesh"] = [
            os.path.join(self.openmvs_bin,
                         "ReconstructMesh"), "dense.mvs", "--max-threads",
            "0" if self.args.num_threads == -1 else str(self.args.num_threads),
            "--output-file", "mesh.mvs"
        ]
        self.ids_to_cmds[3] = "ReconstructMesh"

        # RefineMesh.
        self.cmds["RefineMesh"] = [
            os.path.join(self.openmvs_bin,
                         "RefineMesh"), "mesh.mvs", "--max-threads",
            "0" if self.args.num_threads == -1 else str(self.args.num_threads),
            "--max-face-area",
            str(self.args.max_face_area), "--planar-vertex-ratio", "--resolution-level", "2", "10.0", "--output-file", "mesh_refine.mvs"
        ]
        self.ids_to_cmds[4] = "RefineMesh"

        # TextureMesh.
        self.cmds["TextureMesh"] = [
            os.path.join(self.openmvs_bin, "TextureMesh"),
            "--max-threads",
            "0" if self.args.num_threads == -1 else str(self.args.num_threads),
            "--resolution-level",
            str(self.args.resolution_level),
            "--export-type",
            self.args.export_type,
        ]
        self.ids_to_cmds[5] = "TextureMesh"

        return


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


def parse_args():
    parser = argparse.ArgumentParser(
        description="Dense multi-view stereo using OpenMVS from COLMAP")
    parser.add_argument("-i",
                        "--input_path",
                        help="path to input model folder",
                        type=str,
                        required=True)
    parser.add_argument("--image_path",
                        help="path to the images",
                        type=str,
                        required=True)
    parser.add_argument("-o",
                        "--output_path",
                        help="path to output folder",
                        type=str,
                        required=True)
    parser.add_argument("--tasks",
                        help="tasks to process (-1 - process all tasks)",
                        type=int,
                        nargs="+",
                        default=-1)
    parser.add_argument("--chunks",
                        help="chunks to process (-1 - process all chunks)",
                        type=int,
                        nargs="+",
                        default=-1)
    group = parser.add_argument_group("Options",
                                      "Options for dense multi-view stereo")
    group.add_argument("--num_threads",
                       help="number of threads",
                       type=int,
                       default=-1)
    group.add_argument("--split_model",
                       help="whether to split input model",
                       type=bool,
                       default=False)
    group.add_argument("--split_type",
                       help="{tiles, extent, parts}",
                       type=str,
                       default="parts")
    group.add_argument("--split_params",
                       help="params to split model",
                       type=str,
                       default="")
    group.add_argument("--overlap_ratio",
                       help="overlap ratio for splitting model",
                       type=float,
                       default=0.0)
    group.add_argument(
        "--resolution_level",
        help="how many times to scale down the images for mesh texturing",
        type=int,
        default=0)
    group.add_argument("--max_resolution",
                       help="maximum image resolution",
                       type=int,
                       default=800)
    group.add_argument("--min_resolution",
                       help="mininum image resolution",
                       type=int,
                       default=640)
    group.add_argument(
        "--refine_mesh",
        help=
        "whether to refine mesh (note that this step requires time and memory, make sure you have sufficient memory)",
        type=bool,
        default=False)
    group.add_argument(
        "--max_face_area",
        help=
        "maxinum face area projected in any pair of images that is not subdivided (0 - disabled)",
        type=int,
        default=32)

    group.add_argument(
        "--export_type",
        help="file type used to export the 3D scene (ply, obj, glb or gltf)",
        type=str,
        default="obj")
    args = parser.parse_args()
    return args


def main():
    args = parse_args()

    pipeline = ColmapOpenMVSPipeline(args)

    pipeline.launch()


if __name__ == "__main__":
    main()
