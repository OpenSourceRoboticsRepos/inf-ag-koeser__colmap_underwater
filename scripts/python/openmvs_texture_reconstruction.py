import argparse
import subprocess

def parse_args():
    parser = argparse.ArgumentParser(description = "Texture reconstruction using OpenMVS")
    parser.add_argument("--input_model", required=True, help = "path to input model folder")
    args = parser.parse_args()
    return args

def main():
    args = parse_args()

    

if __name__ == "__main__":
    main()