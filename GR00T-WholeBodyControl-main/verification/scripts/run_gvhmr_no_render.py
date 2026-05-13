#!/usr/bin/env python3
"""Run GVHMR demo inference and skip CUDA-only mesh rendering."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import torch


def patch_cpu() -> None:
    import lightning
    import pytorch_lightning

    torch.Tensor.cuda = lambda self, *args, **kwargs: self
    torch.nn.Module.cuda = lambda self, *args, **kwargs: self
    lightning.pytorch.core.module.LightningModule.cuda = lambda self, *args, **kwargs: self
    pytorch_lightning.LightningModule.cuda = lambda self, *args, **kwargs: self
    torch.cuda.get_device_name = lambda *args, **kwargs: "cpu-fallback"
    torch.cuda.get_device_properties = lambda *args, **kwargs: "cpu-fallback"
    torch.cuda.current_device = lambda: 0
    torch.cuda.is_available = lambda: False

    import hmr4d.utils.preproc as preproc_pkg
    import hmr4d.utils.preproc.tracker as tracker_mod
    from hmr4d.utils.video_io_utils import get_video_lwh
    from tqdm import tqdm

    def track_cpu(self, video_path):
        cfg = {"device": "cpu", "conf": 0.5, "classes": 0, "verbose": False, "stream": True}
        results = self.yolo.track(video_path, **cfg)
        history = []
        for result in tqdm(results, total=get_video_lwh(video_path)[0], desc="YoloV8 Tracking"):
            if result.boxes.id is not None:
                track_ids = result.boxes.id.int().cpu().tolist()
                boxes = result.boxes.xyxy.cpu().numpy()
                history.append([{"id": track_ids[i], "bbx_xyxy": boxes[i]} for i in range(len(track_ids))])
            else:
                history.append([])
        return history

    tracker_mod.Tracker.track = track_cpu
    preproc_pkg.Tracker.track = track_cpu


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--video", required=True)
    parser.add_argument("--output-root", required=True)
    parser.add_argument("--static-cam", action="store_true")
    parser.add_argument("--cpu", action="store_true")
    args = parser.parse_args()

    if args.cpu or not torch.cuda.is_available():
        patch_cpu()

    from tools.demo.demo import load_data_dict, parse_args_to_cfg, run_preprocess
    import hydra
    from hmr4d.model.gvhmr.gvhmr_pl_demo import DemoPL
    from hmr4d.utils.net_utils import detach_to_cpu

    sys.argv = ["run_gvhmr_no_render", "--video", args.video, "--output_root", args.output_root]
    if args.static_cam:
        sys.argv.append("--static_cam")

    cfg = parse_args_to_cfg()
    paths = cfg.paths
    run_preprocess(cfg)
    data = load_data_dict(cfg)

    if not Path(paths.hmr4d_results).exists():
        model: DemoPL = hydra.utils.instantiate(cfg.model, _recursive_=False)
        model.load_pretrained_model(cfg.ckpt_path)
        model = model.eval().cuda()
        pred = model.predict(data, static_cam=cfg.static_cam)
        torch.save(detach_to_cpu(pred), paths.hmr4d_results)

    print(paths.hmr4d_results)


if __name__ == "__main__":
    main()
