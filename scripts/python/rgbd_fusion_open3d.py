import os
import argparse
import numpy as np
import open3d as o3d
import cv2
from tqdm import tqdm

from read_write_dense import read_array
from read_write_model import *

def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--workspace_path", required=True)
    parser.add_argument("--skip_exporting", required=False, 
                        help="whether to skip the data exporting step \
                        (select True if the data has been exported already).", default=False)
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
            rgb = cv2.resize(rgb, dsize=(w,h), interpolation=cv2.INTER_AREA)
        
        min_depth_percentile = 5
        max_depth_percentile = 95
        min_depth, max_depth = np.percentile(
            depth, [min_depth_percentile, max_depth_percentile])
        depth[depth < min_depth] = min_depth
        depth[depth > max_depth] = max_depth

        depth = (depth * 5000).astype(np.uint16) 
        cv2.imwrite(os.path.join(output_path, "color", image.name), rgb)
        cv2.imwrite(os.path.join(output_path, "depth", image.name.split(".")[0] + ".png"), depth)

def rgbd_fusion(cameras, images, data_path):
    color_dir = os.path.join(data_path, "color")
    depth_dir = os.path.join(data_path, "depth")

    volume = o3d.pipelines.integration.ScalableTSDFVolume(
        voxel_length = 4.0 / 512.0,
        sdf_trunc = 0.04,
        color_type = o3d.pipelines.integration.TSDFVolumeColorType.RGB8
    )

    for _, image in tqdm(images.items()):
        camera = cameras[image.camera_id]
        color = o3d.io.read_image(os.path.join(color_dir, image.name))
        depth = o3d.io.read_image(os.path.join(depth_dir, image.name.split(".")[0] + ".png"))
        rgbd = o3d.geometry.RGBDImage.create_from_tum_format(color, depth, convert_rgb_to_intensity=False)

        h, w, _ = np.asarray(color).shape
        scale = float(h) / float(camera.height)

        camera_o3d = o3d.camera.PinholeCameraIntrinsic(w, h, camera.params[0] * scale, camera.params[1] * scale, 
                                                        camera.params[2] * scale, camera.params[3] * scale)
    
        T_w2c = np.eye(4, dtype=np.float64)
        T_w2c[:3,:3] = image.qvec2rotmat()
        T_w2c[:3,3] = image.tvec
        volume.integrate(rgbd, camera_o3d, T_w2c)
 
    print("Extracting a triangle mesh from the volume.")
    mesh = volume.extract_triangle_mesh()
    mesh.compute_vertex_normals()
    o3d.io.write_triangle_mesh(os.path.join(data_path, "mesh.ply"), mesh)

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
    
    rgbd_fusion(cameras, images, output_path)
    

if __name__ == "__main__":
    main()