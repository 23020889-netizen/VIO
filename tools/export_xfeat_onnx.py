"""
Xuất bộ phát hiện điểm XFeat (CVPR 2024, Apache-2.0) sang ONNX cho Jetson Nano.

Chạy trên PC có PyTorch (không cần trên Jetson):
    git clone https://github.com/verlab/accelerated_features.git
    python tools/export_xfeat_onnx.py --xfeat-repo accelerated_features --width 320 --height 224

Đầu ra: models/xfeat_detector_<W>x<H>.onnx với
    input     : image      (1, 1, H, W) float32, ảnh xám 0..255 (mạng tự InstanceNorm)
    output 0  : keypoints  (1, 65, H/8, W/8) logits (chuẩn SuperPoint)
    output 1  : heatmap    (1, 1, H/8, W/8) độ tin cậy
Nhánh descriptor (64-D) bị cắt bỏ vì front-end dùng KLT để bám điểm -> mô hình nhẹ hơn.

Trên Jetson Nano (JetPack 4.6, TensorRT 8.2) có thể build engine FP16:
    /usr/src/tensorrt/bin/trtexec --onnx=models/xfeat_detector_320x224.onnx --fp16 \
        --saveEngine=models/xfeat_detector_320x224.trt
và chạy qua onnxruntime-gpu (TensorrtExecutionProvider) từ Jetson Zoo.
"""

import argparse
import os
import sys


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--xfeat-repo", required=True, help="Đường dẫn repo verlab/accelerated_features")
    ap.add_argument("--width", type=int, default=320)
    ap.add_argument("--height", type=int, default=224)
    ap.add_argument("--opset", type=int, default=11, help="opset 11 tương thích TensorRT 8.x / OpenCV 4.x")
    ap.add_argument("--out", type=str, default=None)
    args = ap.parse_args()
    assert args.width % 32 == 0 and args.height % 32 == 0, "W, H phải là bội số của 32"

    import torch
    sys.path.insert(0, os.path.abspath(args.xfeat_repo))
    from modules.model import XFeatModel

    class XFeatDetector(torch.nn.Module):
        def __init__(self, net):
            super().__init__()
            self.net = net

        def forward(self, image):
            # Bỏ qua nhánh descriptor/fusion: chỉ cần block1 + skip1 + keypoint_head + heatmap_head
            n = self.net
            x = n.norm(image)
            x1 = n.block1(x)
            x2 = n.block2(x1 + n.skip1(x))
            x3 = n.block3(x2)
            x4 = n.block4(x3)
            x5 = n.block5(x4)
            x4 = torch.nn.functional.interpolate(x4, (x3.shape[-2], x3.shape[-1]), mode='bilinear', align_corners=False)
            x5 = torch.nn.functional.interpolate(x5, (x3.shape[-2], x3.shape[-1]), mode='bilinear', align_corners=False)
            feats = n.block_fusion(x3 + x4 + x5)
            heatmap = n.heatmap_head(feats)
            keypoints = n.keypoint_head(n._unfold2d(x, ws=8))
            return keypoints, heatmap

    net = XFeatModel()
    weights = os.path.join(args.xfeat_repo, "weights", "xfeat.pt")
    net.load_state_dict(torch.load(weights, map_location="cpu", weights_only=True))
    net.eval()
    model = XFeatDetector(net).eval()

    out = args.out or os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "models",
                                   f"xfeat_detector_{args.width}x{args.height}.onnx")
    dummy = torch.rand(1, 1, args.height, args.width) * 255.0
    torch.onnx.export(model, dummy, out, opset_version=args.opset,
                      input_names=["image"], output_names=["keypoints", "heatmap"],
                      do_constant_folding=True, dynamo=False)
    print(f"[EXPORT] Saved {os.path.abspath(out)}")


if __name__ == "__main__":
    main()
