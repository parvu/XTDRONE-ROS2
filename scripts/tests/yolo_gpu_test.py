#!/usr/bin/env python3
"""Offline check of the chapter 23 GPU detector: the PyTorch runner of the Darknet files gives the
same network output as OpenCV (no simulation; needs the weights, downloaded on first use)."""
import sys

import cv2
import numpy as np

from xtdrone_py.yolo import yolo_files
from xtdrone_py.yolo_torch import Darknet, torch_cuda

torch = torch_cuda()
if torch is None:  # without a CUDA PyTorch the same code is compared on the CPU
    import torch
cfg, weights, _ = yolo_files()
device = "cuda" if torch.cuda.is_available() else "cpu"
net = cv2.dnn.readNetFromDarknet(cfg, weights)
ours = Darknet(torch, cfg, weights, device)
image = np.random.default_rng(0).integers(0, 256, (360, 640, 3), np.uint8)
image = cv2.GaussianBlur(image, (31, 31), 8)
for size in ((960, 544), (416, 416)):
    net.setInput(cv2.dnn.blobFromImage(image, 1 / 255.0, size, swapRB=True))
    expected = np.concatenate(net.forward(net.getUnconnectedOutLayersNames()))
    got = ours.forward(image, size).cpu().numpy()
    assert got.shape == expected.shape, (got.shape, expected.shape)
    assert np.abs(got[:, :5] - expected[:, :5]).max() < 2e-3, np.abs(got[:, :5] - expected[:, :5]).max(0)
    kept = expected[:, 5:] > 0  # OpenCV zeroes the class scores below the cfg's threshold
    assert not kept.any() or np.abs(got[:, 5:][kept] - expected[:, 5:][kept]).max() < 2e-3
    boxes = ours.detector(size).detect(image, 0.01, 0.4)
    assert len(boxes[0]) == len(boxes[1]) == len(boxes[2])
print(f"PASS yolo_gpu ({device})")
sys.exit(0)
