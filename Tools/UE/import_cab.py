"""Imports the cab meshes from Art/Cab into /Game/Excavator/Cab, and the
body meshes from Art/Machine into /Game/Excavator/Machine.

Run inside the Unreal Editor: Tools > Execute Python Script... and pick this
file (needs the Python Editor Script Plugin, enabled in ExcaSimulator.uproject).
Running it again re-imports and replaces the meshes after build_cab.py has
regenerated the FBX files (build_cab.py and build_machine.py).
"""

import os

import unreal

CAB_MESHES = [
    "SM_CabInterior",
    "SM_CabGlass",
    "SM_JoystickLeft",
    "SM_JoystickRight",
    "SM_TravelLeverLeft",
    "SM_TravelLeverRight",
]
MACHINE_MESHES = ["SM_Undercarriage", "SM_Upper", "SM_Boom", "SM_Arm", "SM_Bucket", "SM_GuideLink",
                  "SM_PushLink"] + [
    "SM_{}{}".format(c, part)
    for c in ("BoomCylLeft", "BoomCylRight", "ArmCyl", "BucketCyl")
    for part in ("Barrel", "Rod")
]
SETS = [("Cab", "/Game/Excavator/Cab", CAB_MESHES), ("Machine", "/Game/Excavator/Machine", MACHINE_MESHES)]


def main():
    project_dir = unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir())
    tasks = []
    for folder, destination, meshes in SETS:
        source_dir = os.path.join(project_dir, "Art", folder)
        for name in meshes:
            path = os.path.join(source_dir, name + ".fbx")
            if not os.path.isfile(path):
                unreal.log_error("Missing {} (run the Tools/Blender scripts first)".format(path))
                continue
            task = unreal.AssetImportTask()
            task.filename = path
            task.destination_path = destination
            task.destination_name = name
            task.automated = True
            task.replace_existing = True
            task.save = True
            tasks.append(task)

    unreal.AssetToolsHelpers.get_asset_tools().import_asset_tasks(tasks)
    for task in tasks:
        unreal.log("Imported {} -> {}".format(task.filename, list(task.imported_object_paths)))


main()
