#!/usr/bin/env python3
import hbm_runtime
import numpy as np

MODEL_PATH = '/home/sunrise/yolo11n_pose_bayese_640x640_nv12.bin'
model = hbm_runtime.HB_HBMRuntime(MODEL_PATH)
model_name = model.model_names[0]
output_quants = model.output_quants[model_name]
output_names = model.output_names[model_name]

print(f"Output names: {output_names}")
for name in output_names[:3]:
    quant = output_quants[name]
    print(f"\n{name}:")
    print(f"  Type: {type(quant)}")
    print(f"  Dir: {[attr for attr in dir(quant) if not attr.startswith('_')]}")
    print(f"  scale: {quant.scale}, type: {type(quant.scale)}")
    print(f"  zero_point: {quant.zero_point}, type: {type(quant.zero_point)}")
    if hasattr(quant, 'shape'):
        print(f"  shape: {quant.shape}")
    if hasattr(quant, 'axis'):
        print(f"  axis: {quant.axis}")
