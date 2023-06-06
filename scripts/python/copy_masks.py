import os
import argparse
from pathlib import Path
from tqdm import tqdm
import cv2

def get_recursive_file_list(path: Path):
    lst = []
    for p in path.rglob("*"):
        if p.is_file():
            lst.append(p)
    return lst

def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "-i",
        "--image_path",
        help="path to the image directory",
        type=str,
        required=True,
    )
    parser.add_argument(
        "-m",
        "--mask_path",
        help="path to the mask image",
        type=str,
        required=True,
    )
    parser.add_argument(
        "-o",
        "--output_path",
        help="path to the output directory",
        type=str,
        required=True,
    )
    args = parser.parse_args()
    return args

def main():
    args = parse_args()

    image_path = Path(args.image_path)
    image_paths = get_recursive_file_list(image_path)
    image_paths = sorted(image_paths)

    os.makedirs(args.output_path, exist_ok=True) 

    mask = cv2.imread(args.mask_path)
    for path in tqdm(image_paths):
        mask_path = path.as_posix()[len(image_path.as_posix() + "/"):]
        mask_path = (Path(args.output_path) / Path(mask_path)).as_posix() + ".png"
        cv2.imwrite(mask_path, mask)


if __name__ == "__main__":
    main()