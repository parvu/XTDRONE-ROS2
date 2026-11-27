"""Runs a Darknet .cfg/.weights (YOLOv3/v4 tiny) with PyTorch on an NVIDIA GPU.

The OpenCV of Ubuntu has no CUDA support, so yolo.py uses this when a CUDA PyTorch is available:
the one in ~/.cache/xtdrone/gpu (scripts/install_yolo_gpu.sh), else the one Python finds.
Only the layers the tiny networks use are implemented: convolutional, route, maxpool, upsample, yolo.
"""
import glob
import os
import sys

import numpy as np

try:
    import cv2
except ImportError:  # pragma: no cover (yolo.py's other nodes run without OpenCV)
    cv2 = None

GPU_ENV = os.path.expanduser("~/.cache/xtdrone/gpu")


def torch_cuda():
    """The torch module if it can use a GPU, else None."""
    for site in glob.glob(os.path.join(GPU_ENV, "lib", "python3*", "site-packages")):
        if site not in sys.path:
            sys.path.insert(0, site)  # ahead of a CPU-only torch installed for the user
    try:
        import torch
    except ImportError:
        return None
    return torch if torch.cuda.is_available() else None


def parse_cfg(path):
    sections = []
    with open(path) as f:
        for line in (raw.strip() for raw in f):
            if line.startswith("["):
                sections.append({"type": line[1:-1]})
            elif line and not line.startswith("#"):
                key, value = line.split("=", 1)
                sections[-1][key.strip()] = value.strip()
    return sections[0], sections[1:]


class Darknet:

    def __init__(self, torch, cfg, weights, device="cuda"):
        self.torch, self.device = torch, device
        net, self.layers = parse_cfg(cfg)
        data = np.fromfile(weights, np.uint8)
        major, minor = np.frombuffer(data[:8], np.int32)
        start = 12 + (8 if major * 10 + minor >= 2 else 4)  # version, then the count of images seen
        values, used = np.frombuffer(data[start:], np.float32), 0

        def take(*shape):
            nonlocal used
            n = int(np.prod(shape))
            part = values[used:used + n].reshape(shape)
            used += n
            return torch.from_numpy(part.copy()).to(device)

        channels, c = [], int(net.get("channels", 3))
        for layer in self.layers:
            kind = layer["type"]
            if kind == "convolutional":
                n, size = int(layer["filters"]), int(layer["size"])
                if int(layer.get("batch_normalize", 0)):
                    bias, scale, mean, var = take(n), take(n), take(n), take(n)
                    layer["norm"] = (mean, var, scale, bias)
                    layer["bias"] = None
                else:
                    layer["bias"] = take(n)
                layer["weight"] = take(n, c, size, size)
                c = n
            elif kind == "route":
                layer["from"] = [int(i) for i in layer["layers"].split(",")]
                c = sum(channels[i] for i in layer["from"]) // int(layer.get("groups", 1))
            elif kind not in ("maxpool", "upsample", "yolo"):
                raise ValueError(f"{cfg}: layer [{kind}] is not supported on the GPU")
            channels.append(c)
        if used != len(values):
            raise ValueError(f"{weights} does not match {cfg}")

    def forward(self, bgr, size):
        """All boxes of the image at the network input `size` (w, h), one row each as OpenCV gives them:
        center x, center y, width, height (fractions of the image), objectness, class scores."""
        torch, f = self.torch, self.torch.nn.functional
        rgb = cv2.resize(bgr, size, interpolation=cv2.INTER_LINEAR)[:, :, ::-1].copy()
        x = torch.from_numpy(rgb).to(self.device).permute(2, 0, 1)[None].float() / 255.0
        outputs, found = [], []
        with torch.inference_mode():
            for i, layer in enumerate(self.layers):
                kind = layer["type"]
                if kind == "convolutional":
                    k = int(layer["size"])
                    x = f.conv2d(x, layer["weight"], layer["bias"], int(layer.get("stride", 1)),
                                 k // 2 if int(layer.get("pad", 0)) else 0)
                    if "norm" in layer:
                        mean, var, scale, bias = layer["norm"]
                        x = f.batch_norm(x, mean, var, scale, bias, False, 0.0, 1e-5)
                    if layer.get("activation") == "leaky":
                        x = f.leaky_relu(x, 0.1)
                elif kind == "route":
                    x = torch.cat([outputs[j if j >= 0 else i + j] for j in layer["from"]], 1)
                    groups = int(layer.get("groups", 1))
                    if groups > 1:
                        x = x.chunk(groups, 1)[int(layer.get("group_id", 0))]
                elif kind == "maxpool":
                    x = f.max_pool2d(x, int(layer["size"]), int(layer["stride"]))
                elif kind == "upsample":
                    x = f.interpolate(x, scale_factor=int(layer["stride"]), mode="nearest")
                else:
                    found.append(self.boxes(x, layer, size))
                outputs.append(x)
            return torch.cat(found)

    def boxes(self, x, layer, size):
        torch = self.torch
        anchors = [float(v) for v in layer["anchors"].split(",")]
        mask = [int(v) for v in layer["mask"].split(",")]
        anchors = torch.tensor([anchors[2 * m:2 * m + 2] for m in mask], device=x.device)
        h, w = x.shape[2:]
        p = x[0].reshape(len(mask), -1, h, w).permute(2, 3, 0, 1)  # row, column, anchor, value
        s = float(layer.get("scale_x_y", 1.0))
        grid_y, grid_x = torch.meshgrid(torch.arange(h, device=x.device), torch.arange(w, device=x.device),
                                        indexing="ij")
        grid = torch.stack((grid_x, grid_y), -1)[:, :, None, :]
        xy = (p[..., :2].sigmoid() * s - (s - 1) / 2 + grid) / torch.tensor((w, h), device=x.device)
        wh = p[..., 2:4].exp() * anchors / torch.tensor(size, device=x.device)
        obj = p[..., 4:5].sigmoid()
        return torch.cat((xy, wh, obj, p[..., 5:].sigmoid() * obj), -1).reshape(-1, p.shape[-1])

    def detector(self, size):
        """An object with the detect() of cv2.dnn_DetectionModel at this network input size."""
        return Detector(self, tuple(size))


class Detector:

    def __init__(self, net, size):
        self.net, self.size = net, size

    def detect(self, bgr, conf, nms):
        out = self.net.forward(bgr, self.size)
        scores, classes = out[:, 5:].max(1)
        keep = scores > conf
        box, scores, classes = out[keep, :4].cpu().numpy(), scores[keep].cpu().numpy(), classes[keep].cpu().numpy()
        height, width = bgr.shape[:2]
        box = box * (width, height, width, height)
        corner = np.clip(box[:, :2] - box[:, 2:] / 2, 0, (width - 1, height - 1)).astype(int)
        extent = np.clip(box[:, 2:].astype(int), 1, (width, height) - corner)
        rects = np.hstack((corner, extent))
        chosen = []
        for c in np.unique(classes):  # non-maximum suppression per class
            i = np.flatnonzero(classes == c)
            picked = cv2.dnn.NMSBoxes(rects[i].tolist(), scores[i].tolist(), conf, nms)
            chosen.extend(i[np.array(picked, int).ravel()])
        return classes[chosen], scores[chosen], rects[chosen]
