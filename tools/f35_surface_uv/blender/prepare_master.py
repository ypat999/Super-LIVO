"""Create car_body_master.blend from extracted panel PLYs and reference mesh."""

import json
import sys
from pathlib import Path

import bpy


def main():
    argv = sys.argv[sys.argv.index("--") + 1:]
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", required=True)
    args = parser.parse_args(argv)
    run = Path(args.run_dir)
    panels_dir = run / "03_panels" / "panels"
    bpy.ops.wm.read_factory_settings(use_empty=True)
    collection = bpy.data.collections.new("F35_PANELS")
    bpy.context.scene.collection.children.link(collection)
    objects = []
    for ply in sorted(panels_dir.glob("*.ply")):
        bpy.ops.wm.ply_import(filepath=str(ply))
        obj = bpy.context.selected_objects[0]
        # Move from scene collection into the panel collection without transforms.
        for coll in list(obj.users_collection):
            coll.objects.unlink(obj)
        collection.objects.link(obj)
        obj["panel_name"] = ply.stem
        obj["coordinate_frame"] = "existing_poisson_centred_frame"
        obj["status"] = "APPROXIMATE_SCAN_SKIN_NEEDS_SEAM_REVIEW"
        objects.append(obj)
    reference = Path("/home/ywj/git/Super-LIVO/output/f35_reconstruction/f35_poisson_v1.ply")
    if reference.is_file():
        bpy.ops.wm.ply_import(filepath=str(reference))
        obj = bpy.context.selected_objects[0]
        obj.name = "REFERENCE_full_previous_poisson"
        obj.hide_render = True
        obj.hide_set(True)
        obj["role"] = "reference_only_not_uv_input"
    bpy.ops.wm.save_as_mainfile(filepath=str(run / "03_panels" / "car_body_master.blend"))
    print("MASTER_SAVED", len(objects), "panels")


if __name__ == "__main__":
    main()
