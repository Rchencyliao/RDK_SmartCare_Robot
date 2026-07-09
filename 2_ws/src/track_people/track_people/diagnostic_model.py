#!/usr/bin/env python3
# Copyright (c) 2024, sunrise.
# Diagnostic script to analyze model output structure

import cv2
import numpy as np
import hbm_runtime
from time import time

# Model path
MODEL_PATH = '/home/sunrise/yolo11n_pose_bayese_640x640_nv12.bin'

print(f"Loading model from: {MODEL_PATH}")

# Initialize HBM runtime with model
model = hbm_runtime.HB_HBMRuntime(MODEL_PATH)

# Extract model I/O info
model_name = model.model_names[0]
input_names = model.input_names[model_name]
output_names = model.output_names[model_name]
input_shapes = model.input_shapes[model_name]
output_quants = model.output_quants[model_name]

# Get model input resolution
input_H = input_shapes[input_names[0]][2]
input_W = input_shapes[input_names[0]][3]

# Get output shapes
output_shapes = model.output_shapes[model_name]

print(f"\n=== Model Info ===")
print(f"Model name: {model_name}")
print(f"Input names: {input_names}")
print(f"Input shape: {input_shapes[input_names[0]]}")
print(f"Input size: {input_W}x{input_H}")
print(f"\nOutput names ({len(output_names)} outputs):")
for i, name in enumerate(output_names):
    print(f"  [{i}] {name}")
    print(f"      shape: {output_shapes[name] if name in output_shapes else 'N/A'}")
    print(f"      quant: {output_quants[name] if name in output_quants else 'N/A'}")

# Try to load a test image
test_img_path = '/app/pydev_demo/04_pose_sample/01_ultralytics_yolo11_pose/bus.jpg'
print(f"\n=== Test Image ===")
print(f"Loading test image from: {test_img_path}")

try:
    img = cv2.imread(test_img_path)
    if img is None:
        print("Failed to load test image, using blank image")
        img = np.zeros((480, 640, 3), dtype=np.uint8)
    else:
        print(f"Loaded image shape: {img.shape}")
except Exception as e:
    print(f"Error loading image: {e}, using blank image")
    img = np.zeros((480, 640, 3), dtype=np.uint8)

# Preprocess
print(f"\n=== Preprocessing ===")
resized = cv2.resize(img, (input_W, input_H))
print(f"Resized to: {resized.shape}")

# Convert to NV12
yuv = cv2.cvtColor(resized, cv2.COLOR_BGR2YUV_I420)
y, u, v = cv2.split(yuv)
u = cv2.resize(u, (input_W // 2, input_H // 2))
v = cv2.resize(v, (input_W // 2, input_H // 2))
nv12 = np.concatenate((y.reshape(-1), u.reshape(-1), v.reshape(-1)), axis=0)
nv12 = nv12.reshape((1, input_H * 3 // 2, input_W, 1))
print(f"NV12 shape: {nv12.shape}")

# Create input tensor
input_tensor = {
    model_name: {
        input_names[0]: nv12
    }
}

# Run inference
print(f"\n=== Inference ===")
start_time = time()
outputs = model.run(input_tensor)
inference_time = time() - start_time
print(f"Inference time: {inference_time:.4f}s")

# Extract model outputs
model_outputs = outputs[model_name]
print(f"\n=== Model Outputs ===")
print(f"Type of outputs: {type(model_outputs)}")

# Check if outputs is a dict or list
if isinstance(model_outputs, dict):
    print(f"Number of outputs (dict): {len(model_outputs)}")
    for name, output in model_outputs.items():
        print(f"\nOutput name: {name}")
        print(f"  Type: {type(output)}")
        print(f"  Shape: {output.shape if hasattr(output, 'shape') else 'N/A'}")
        print(f"  Dtype: {output.dtype if hasattr(output, 'dtype') else 'N/A'}")
        print(f"  Min/Max: {output.min():.2f}/{output.max():.2f}" if hasattr(output, 'min') else "")
elif isinstance(model_outputs, (list, tuple)):
    print(f"Number of outputs (list/tuple): {len(model_outputs)}")
    for i, output in enumerate(model_outputs):
        print(f"\nOutput [{i}]:")
        print(f"  Type: {type(output)}")
        print(f"  Shape: {output.shape if hasattr(output, 'shape') else 'N/A'}")
        print(f"  Dtype: {output.dtype if hasattr(output, 'dtype') else 'N/A'}")
        print(f"  Min/Max: {output.min():.2f}/{output.max():.2f}" if hasattr(output, 'min') else "")

# Dequantize and show details
print(f"\n=== Dequantized Outputs ===")
for name, output in model_outputs.items():
    quant = output_quants[name]
    scale = quant['scale']
    zero_point = quant['zero_point']
    fp32_output = (output.astype(np.float32) - zero_point) * scale
    print(f"{name}:")
    print(f"  Original shape: {output.shape}")
    print(f"  Quant: scale={scale}, zero_point={zero_point}")
    print(f"  Dequantized shape: {fp32_output.shape}")
    print(f"  Dequantized min/max: {fp32_output.min():.4f}/{fp32_output.max():.4f}")
    print(f"  Sample values (first 5): {fp32_output.flatten()[:5]}")

print(f"\n=== Diagnostic Complete ===")
