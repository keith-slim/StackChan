"""Keep drive-letter paths usable by cmd.exe when ESP-IDF builds on a Windows share."""

import os
from pathlib import Path


def _keep_drive_paths(ctx, args, _tasks):
    # ESP-IDF resolves directory links before invoking CMake. cmd.exe cannot
    # keep the resulting UNC path as its working directory.
    project = Path(args.project_dir)
    if os.name != "nt" or not project.drive.startswith("\\\\"):
        return

    drive_project = Path(ctx.params["project_dir"]).absolute()
    if not drive_project.drive.endswith(":") or drive_project.resolve() != project:
        return

    args.project_dir = str(drive_project)
    build = Path(args.build_dir)
    if build.is_relative_to(project):
        args.build_dir = str(drive_project / build.relative_to(project))


def action_extensions(_base_actions, _project_path):
    return {"version": "1", "global_action_callbacks": [_keep_drive_paths]}
