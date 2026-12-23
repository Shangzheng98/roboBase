"""Train a small, single-class detector on synthetic color-difference crops."""
import argparse
from pathlib import Path
import random

import cv2
import numpy as np
import onnx
import torch
from torch import nn
from torch.nn import functional as F


def crop(rng, noise):
    # Draw at twice the input resolution for subpixel variation after resampling.
    u = rng.uniform
    img = np.zeros((96, 128), np.uint8)

    def bar(x, y, width, height, roll, value):
        points = cv2.boxPoints(((x, y), (width, height), roll))
        cv2.fillConvexPoly(img, np.rint(points).astype(np.int32), int(value))

    # Low-contrast tinted structures can otherwise resemble paired lamps.
    if rng.random() < 0.65:
        img.fill(int(u(0, 30)))
        for _ in range(rng.randint(3, 12)):
            bar(u(0, 128), u(0, 96), u(4, 96), u(2, 40), u(-60, 60), u(0, 48))
    for _ in range(rng.randint(0, 8)):
        bar(u(0, 128), u(0, 96), u(1, 8), u(1, 8), u(-90, 90), u(20, 220))
    if rng.random() < 0.5:
        bar(u(0, 128), u(0, 96), u(15, 80), u(1, 4), u(-30, 30), u(30, 200))

    cx, cy, roll = u(37, 91), u(23, 73), u(-15, 15)
    separation, length, width = u(30, 62), u(14, 29), u(2, 5)
    dy = separation * np.tan(np.deg2rad(roll)) + u(-2, 2)
    positive = rng.random() < 0.65
    sides = (-1, 1) if positive else rng.choice([(), (-1,), (1,)])
    brightness = u(75, 255)
    for side in sides:
        bar(cx + side * separation / 2, cy + side * dy / 2, width,
            length * u(0.9, 1.1), roll + u(-5, 5), brightness * u(0.65, 1.2))
    if positive and rng.random() < 0.35:
        bar(cx, cy, u(2, 8), u(3, 12), roll, u(10, 80))

    img = cv2.GaussianBlur(img, (7, 7), u(0.25, 1.5))
    img = cv2.resize(img, (64, 48), interpolation=cv2.INTER_AREA)
    img = np.clip(img + noise * u(0, 0.04) * 255 + u(0, 12), 0, 255)
    return img / 255, (positive, cx / 2, cy / 2, (separation + width + 2) / 2,
                       (length + abs(dy) + 1) / 2)


def batch(rng, generator, count=32):
    noise = generator.standard_normal((count, 48, 64), dtype=np.float32)
    images, labels = zip(*(crop(rng, n) for n in noise))
    return torch.from_numpy(np.stack(images))[:, None], torch.tensor(labels, dtype=torch.float32)


def network():
    layers = []
    channels = 1
    for out, k, stride in [(8, 5, 2), (12, 3, 2), (16, 3, 1), (20, 3, 1), (24, 3, 1), (20, 3, 1)]:
        layers.extend([nn.Conv2d(channels, out, k, stride, k // 2, bias=False),
                       nn.BatchNorm2d(out), nn.ReLU()])
        channels = out
    return nn.Sequential(*layers, nn.Conv2d(channels, 5, 1))


def loss(pred, labels):
    # Each cell within 4 px of a panel center learns its offset and box size.
    present, cx, cy, w, h = labels[:, :, None, None].unbind(1)
    x = torch.arange(pred.shape[3])[None, None, :]
    y = torch.arange(pred.shape[2])[None, :, None]
    dx, dy = cx / 4 - x, cy / 4 - y
    pos = (dx.square() + dy.square() <= 1).float() * present
    cls = F.binary_cross_entropy_with_logits(pred[:, 0], pos, pos_weight=torch.tensor(8.))
    targets = torch.stack(torch.broadcast_tensors(dx, dy, (w - 24) / 12, (h - 12) / 8), dim=1)
    reg = ((pred[:, 1:] - targets).square() * pos[:, None]).sum() / pos.sum().clamp(min=1)
    return cls + 0.25 * reg


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--steps', type=int, default=1000)
    parser.add_argument('--output', type=Path, default=Path(__file__).with_name('panel.onnx'))
    args = parser.parse_args()
    if args.steps < 1:
        parser.error("--steps must be positive")
    seed = 2020
    torch.manual_seed(seed)
    torch.set_num_threads(2)
    cv2.setNumThreads(1)
    rng, generator = random.Random(seed), np.random.default_rng(seed)
    model = network()
    optimizer = torch.optim.AdamW(model.parameters(), lr=0.003)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, args.steps, eta_min=0.0003)
    for step in range(1, args.steps + 1):
        images, labels = batch(rng, generator)
        cost = loss(model(images), labels)
        optimizer.zero_grad()
        cost.backward()
        optimizer.step()
        schedule.step()
        if step % 100 == 0:
            print(f"{step}/{args.steps} loss={cost.item():.4f}", flush=True)

    # A fully convolutional network can train on small crops and export at frame size.
    model.eval()
    torch.onnx.export(model, torch.zeros(1, 1, 120, 160), str(args.output),
                      opset_version=12, input_names=['color'], output_names=['boxes'])
    onnx.checker.check_model(str(args.output))
    # Compare the exported detector with the training implementation.
    probe = torch.zeros(1, 1, 120, 160)
    probe[0, 0, 55:65, 67:69] = 0.8
    probe[0, 0, 55:65, 91:93] = 1.0
    exported = cv2.dnn.readNetFromONNX(str(args.output))
    exported.setInput(probe.numpy())
    with torch.no_grad():
        np.testing.assert_allclose(exported.forward(), model(probe).numpy(), rtol=1e-4, atol=1e-4)
    print(f"{args.output}: {args.output.stat().st_size} bytes")


if __name__ == '__main__':
    main()
