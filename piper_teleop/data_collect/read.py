# inspect_hdf5.py
import os
import h5py, sys

script_dir = os.path.dirname(os.path.abspath(__file__))
default_path = os.path.join(script_dir, "data", "episode0.hdf5")
path = sys.argv[1] if len(sys.argv) > 1 else default_path

def print_tree(name, obj):
    indent = "  " * name.count("/")
    if hasattr(obj, "shape"):
        print(f"{indent}{name}  {obj.shape} {obj.dtype}")
    else:
        print(f"{indent}{name}/")

with h5py.File(path, "r") as f:
    print("=== attrs ===")
    for k, v in f.attrs.items():
        print(f"  {k}: {v}")
    print("=== structure ===")
    f.visititems(print_tree)
