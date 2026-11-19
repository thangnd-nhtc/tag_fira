#!/usr/bin/env python3

import os
import sys

common_dir = os.path.realpath(os.path.join(os.path.dirname(__file__), '..', '..', 'QANI', 'DWM3001CDK'))
sys.path.insert(0, common_dir)
from CreateTargetCommon import CreateTargetCommon

if __name__ == "__main__":
    project_base = os.path.realpath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
    target_os = "FreeRTOS"
    board = "DWM3001CDK"
    sample = "VOTA_ECARD"

    create_target = CreateTargetCommon(project_base, target_os, board, sample)
    create_target.run()
