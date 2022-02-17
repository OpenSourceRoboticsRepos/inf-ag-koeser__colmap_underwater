import os
import argparse
import numpy as np
import open3d as o3d
import cv2
from tqdm import tqdm

from read_write_dense import read_array
from read_write_model import *


def parse_args():
    parser = argparse.ArgumentParser(description="TSDF depth maps fusion using Open3D")
    parser.add_argument("--workspace_path", required=True)
    parser.add_argument(
        "--output_name", required=True, help="output filename", default="mesh.ply"
    )
    parser.add_argument(
        "--voxel_length",
        required=False,
        help="single voxel length in meters",
        type=float,
        default=0.005,
    )
    parser.add_argument(
        "--sdf_trunc",
        required=False,
        help="truncation value for the signed distance function (SDF)",
        type=float,
        default=0.02,
    )
    parser.add_argument(
        "--color_map_optimization",
        required=False,
        help="whether to perform color map optimization",
        type=bool,
        default=False,
    )
    parser.add_argument(
        "--non_rigid_optimization",
        required=False,
        help="whether to use non rigid color map optimization",
        type=bool,
        default=True,
    )
    parser.add_argument(
        "--skip_exporting",
        required=False,
        help="whether to skip the data exporting step \
                        (select True if the data has been exported already).",
        type=bool,
        default=False,
    )
    args = parser.parse_args()
    return args


def export_to_open3d_format(images, images_path, depths_path, output_path):
    os.makedirs(os.path.join(output_path, "color"), exist_ok=True)
    os.makedirs(os.path.join(output_path, "depth"), exist_ok=True)

    for image_id, image in images.items():
        print("Exporting image: ", image_id, " ", image.name)
        rgb_path = os.path.join(images_path, image.name)
        depth_path = os.path.join(depths_path, image.name + ".geometric.bin")
        rgb = cv2.imread(rgb_path, cv2.IMREAD_UNCHANGED)
        depth = read_array(depth_path)

        h, w = depth.shape
        if rgb.shape[0] != h or rgb.shape[1] != w:
            rgb = cv2.resize(rgb, dsize=(w, h), interpolation=cv2.INTER_AREA)

        min_depth_percentile = 5
        max_depth_percentile = 95
        min_depth, max_depth = np.percentile(
            depth, [min_depth_percentile, max_depth_percentile]
        )
        depth[depth < min_depth] = min_depth
        depth[depth > max_depth] = max_depth

        depth = (depth * 1000).astype(np.uint16)
        cv2.imwrite(os.path.join(output_path, "color", image.name), rgb)
        cv2.imwrite(
            os.path.join(output_path, "depth", image.name.split(".")[0] + ".png"), depth
        )


def rgbd_fusion(
    cameras,
    images,
    data_path,
    voxel_length,
    sdf_trunc,
    output_name,
    color_map_optimization=False,
    non_rigid_optimization=True,
):
    color_dir = os.path.join(data_path, "color")
    depth_dir = os.path.join(data_path, "depth")

    volume = o3d.pipelines.integration.ScalableTSDFVolume(
        voxel_length=voxel_length,
        sdf_trunc=sdf_trunc,
        color_type=o3d.pipelines.integration.TSDFVolumeColorType.RGB8,
    )

    if color_map_optimization:
        rgbd_images = []
        camera_list = []
        camera_trajectory = o3d.camera.PinholeCameraTrajectory()

    for _, image in tqdm(images.items()):
        camera = cameras[image.camera_id]
        color = o3d.io.read_image(os.path.join(color_dir, image.name))
        depth = o3d.io.read_image(
            os.path.join(depth_dir, image.name.split(".")[0] + ".png")
        )
        rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(
            color, depth, convert_rgb_to_intensity=False
        )

        h, w, _ = np.asarray(color).shape
        scale = float(h) / float(camera.height)

        camera_o3d_intrinsics = o3d.camera.PinholeCameraIntrinsic(
            w,
            h,
            camera.params[0] * scale,
            camera.params[1] * scale,
            camera.params[2] * scale,
            camera.params[3] * scale,
        )
        T_w2c = np.eye(4, dtype=np.float64)
        T_w2c[:3, :3] = image.qvec2rotmat()
        T_w2c[:3, 3] = image.tvec
        volume.integrate(rgbd, camera_o3d_intrinsics, T_w2c)

        if color_map_optimization:
            camera_o3d = o3d.camera.PinholeCameraParameters()
            camera_o3d.intrinsic = camera_o3d_intrinsics
            camera_o3d.extrinsic = T_w2c
            rgbd_images.append(rgbd)
            camera_list.append(camera_o3d)

    if color_map_optimization:
        camera_trajectory.parameters = camera_list

    print("Extracting a triangle mesh from the volume.")
    mesh = volume.extract_triangle_mesh()
    mesh.compute_vertex_normals()
    print(mesh)
    o3d.io.write_triangle_mesh(os.path.join(data_path, output_name), mesh)

    if color_map_optimization:
        print("Performing color map optimization...")
        maximum_iteration = 300
        with o3d.utility.VerbosityContextManager(
            o3d.utility.VerbosityLevel.Debug
        ) as cm:
            if non_rigid_optimization:
                # Run non rigid optimization.
                (
                    mesh,
                    camera_trajectory,
                ) = o3d.pipelines.color_map.run_non_rigid_optimizer(
                    mesh,
                    rgbd_images,
                    camera_trajectory,
                    o3d.pipelines.color_map.NonRigidOptimizerOption(
                        maximum_iteration=maximum_iteration
                    ),
                )
            else:
                # Run rigid optimization.
                mesh, camera_trajectory = o3d.pipelines.color_map.run_rigid_optimizer(
                    mesh,
                    rgbd_images,
                    camera_trajectory,
                    o3d.pipelines.color_map.RigidOptimizerOption(
                        maximum_iteration=maximum_iteration
                    ),
                )

        print("Finished color map optimization")
        print(mesh)
        o3d.io.write_triangle_mesh(os.path.join(data_path, output_name), mesh)


def main():
    args = parse_args()

    image_path = os.path.join(args.workspace_path, "images")
    sparse_path = os.path.join(args.workspace_path, "sparse")
    depth_path = os.path.join(args.workspace_path, "stereo", "depth_maps")
    output_path = os.path.join(args.workspace_path, "open3d")

    # Read model.
    cameras, images, _ = read_model(os.path.join(sparse_path, ""))

    print("num_cameras:", len(cameras))
    print("num_images:", len(images))

    # Export to open3d format.
    if not args.skip_exporting:
        export_to_open3d_format(images, image_path, depth_path, output_path)

    rgbd_fusion(
        cameras,
        images,
        output_path,
        args.voxel_length,
        args.sdf_trunc,
        args.output_name,
        args.color_map_optimization,
        args.non_rigid_optimization,
    )


if __name__ == "__main__":
    main()
