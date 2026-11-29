#!/usr/bin/env python3
"""Generates `layout.json`: the layout of the structs and the values of the constants of the C API of the ZED SDK, as a
C compiler sees them in the headers of every supported release. The ZED SDK is not needed.

    git clone https://github.com/stereolabs/zed-c-api <dir>
    pixi run -e default python src/bitbots_misc/bitbots_zed/tests/golden/generate.py <dir> v5.0 v5.2
"""

import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

STRUCTS = {
    "SL_InitParameters": [
        "input_type", "resolution", "camera_fps", "camera_device_id", "camera_image_flip", "camera_disable_self_calib",
        "enable_right_side_measure", "svo_real_time_mode", "depth_mode", "depth_stabilization",
        "depth_minimum_distance", "depth_maximum_distance", "coordinate_unit", "coordinate_system", "sdk_gpu_id",
        "sdk_verbose", "sensors_required", "enable_image_enhancement", "open_timeout_sec",
        "async_grab_camera_recovery", "grab_compute_capping_fps", "enable_image_validity_check",
        "maximum_working_resolution",
    ],
    "SL_RuntimeParameters": [
        "reference_frame", "enable_depth", "enable_fill_mode", "confidence_threshold", "texture_confidence_threshold",
        "remove_saturated_areas",
    ],
    "SL_CameraParameters": ["fx", "fy", "cx", "cy"],
    "SL_CalibrationParameters": ["left_cam"],
    "SL_Resolution": ["width", "height"],
}
# Enum values by the names the test uses
CONSTANTS = [
    "SL_INPUT_TYPE_USB", "SL_FLIP_MODE_OFF", "SL_FLIP_MODE_ON", "SL_DEPTH_MODE_NONE", "SL_UNIT_METER",
    "SL_COORDINATE_SYSTEM_IMAGE", "SL_REFERENCE_FRAME_CAMERA", "SL_VIEW_LEFT", "SL_MEM_CPU",
    "SL_ERROR_CODE_SUCCESS",
    *[f"SL_RESOLUTION_{n}" for n in
      ["HD4K", "QHDPLUS", "HD2K", "HD1536", "HD1080", "HD1200", "HD720", "SVGA", "VGA", "AUTO"]],
    *[f"SL_VIDEO_SETTINGS_{n}" for n in
      ["BRIGHTNESS", "CONTRAST", "HUE", "SATURATION", "SHARPNESS", "GAMMA", "GAIN", "EXPOSURE", "AEC_AGC",
       "WHITEBALANCE_TEMPERATURE", "WHITEBALANCE_AUTO"]],
]


def program() -> str:
    lines = ['#include <stddef.h>', '#include <stdio.h>', '#include "sl/c_api/types_c.h"', "int main(void) {",
             'printf("{\\"structs\\": {");']
    for i, (struct, fields) in enumerate(STRUCTS.items()):
        lines.append(f'printf("{"," if i else ""}\\"{struct}\\": {{\\"size\\": %zu", sizeof(struct {struct}));')
        for f in fields:
            lines.append(f'printf(", \\"{f}\\": %zu", offsetof(struct {struct}, {f}));')
        lines.append('printf("}");')
    lines.append('printf("}, \\"constants\\": {");')
    for i, c in enumerate(CONSTANTS):
        lines.append(f'printf("{"," if i else ""}\\"{c}\\": %d", (int){c});')
    lines += ['printf("}}");', "return 0;", "}"]
    return "\n".join(lines)


def main() -> None:
    repository, tags = Path(sys.argv[1]).resolve(), sys.argv[2:]
    result = {}
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        # The types only need the names of CUDA
        (work / "cuda.h").write_text("typedef void* CUcontext;\ntypedef void* CUdeviceptr;\n")
        (work / "layout.c").write_text(program())
        for tag in tags:
            header = work / tag / "sl" / "c_api" / "types_c.h"
            header.parent.mkdir(parents=True)
            header.write_bytes(subprocess.check_output(
                ["git", "-C", str(repository), "show", f"{tag}:include/sl/c_api/types_c.h"]))
            binary = work / f"layout-{tag}"
            subprocess.check_call(
                [os.environ.get("CC", "cc"), "-I", str(work / tag), "-I", str(work), str(work / "layout.c"), "-o",
                 str(binary)])
            result[tag] = json.loads(subprocess.check_output([str(binary)]))
    Path(__file__).with_name("layout.json").write_text(json.dumps(result, indent=1) + "\n")


if __name__ == "__main__":
    main()
