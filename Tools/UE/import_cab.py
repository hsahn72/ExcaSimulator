"""Imports the cab meshes from Art/Cab into /Game/Excavator/Cab.

Run inside the Unreal Editor: Tools > Execute Python Script... and pick this
file (needs the Python Editor Script Plugin, enabled in ExcaSimulator.uproject).
Running it again re-imports and replaces the meshes after build_cab.py has
regenerated the FBX files.
"""

import os

import unreal

DESTINATION = "/Game/Excavator/Cab"
MESHES = [
    "SM_CabInterior",
    "SM_CabGlass",
    "SM_JoystickLeft",
    "SM_JoystickRight",
    "SM_TravelLeverLeft",
    "SM_TravelLeverRight",
]


def main():
    project_dir = unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir())
    source_dir = os.path.join(project_dir, "Art", "Cab")

    tasks = []
    for name in MESHES:
        path = os.path.join(source_dir, name + ".fbx")
        if not os.path.isfile(path):
            unreal.log_error("Missing {} (run Tools/Blender/build_cab.py first)".format(path))
            continue
        task = unreal.AssetImportTask()
        task.filename = path
        task.destination_path = DESTINATION
        task.destination_name = name
        task.automated = True
        task.replace_existing = True
        task.save = True
        tasks.append(task)

    unreal.AssetToolsHelpers.get_asset_tools().import_asset_tasks(tasks)
    for task in tasks:
        unreal.log("Imported {} -> {}".format(task.filename, list(task.imported_object_paths)))


main()
