# Automatic alignment models

The app's **Download models** button downloads ALIKED n16rot and LightGlue from
the pinned [bukuroo/ALIKED-LightGlue-ONNX](https://huggingface.co/bukuroo/ALIKED-LightGlue-ONNX/tree/1c577ac)
model repository. The files are checked and saved in the user's application data
directory, under `camera_lidar_calibration/models/bukuroo-1c577ac`. Python is not
needed to download or run them. The steps below describe an alternative offline
export of standard ALIKED n16 and LightGlue.

The app runs the models through C++ ONNX Runtime. Python is only needed to
export and validate models offline. ONNX Runtime **1.32 or newer**, with the CPU
provider, is required: version 1.24.4 cannot execute the exported DeformConv
operator on CPU. The model files remain outside this repository.

Obtain the source checkouts and official weights once, then export without network
access. Use the exact revisions below; their licenses also apply to the exported
models. The ALIKED source includes its `aliked-n16.pth` weights.

```sh
git clone https://github.com/colmap/ALIKED-ONNX.git aliked-source
git -C aliked-source checkout 683d7c65197395c0b3f01ebe76e1084a27e73a65
git clone https://github.com/cvg/LightGlue.git lightglue-source
git -C lightglue-source checkout 5a650c444718caffc2669dc0094cde908f42dd73
git clone https://github.com/fabio-sim/LightGlue-ONNX.git lightglue-onnx-source
git -C lightglue-onnx-source checkout d12b4ba1632f558234e3f084e1f3d8bdf9147890
curl -fL https://github.com/cvg/LightGlue/releases/download/v0.1_arxiv/aliked_lightglue.pth -o aliked_lightglue.pth
uv run --script tools/automatic_alignment/export_models.py \
  --aliked-source aliked-source --lightglue-source lightglue-source \
  --onnx-source lightglue-onnx-source --matcher-weights aliked_lightglue.pth \
  --output models
```

The exporter writes two self-contained models and `model_contract.json`. It
checks ONNX structure and compares CPU inference to the source models, matching
keypoints by position because ties can change their order. The app verifies the
model checksums in the manifest before loading them. Move all three files together.
The default graph uses 512 features on a 512 × 512 letterboxed RGB image. It uses
standard ALIKED n16 and LightGlue's ALIKED weights, not RaCo-ALIKED.

The development qualification used PyTorch 2.15.0, torchvision 0.29.2, ONNX
1.23.2, and ONNX Runtime 1.32.0 on macOS arm64 CPU. The largest observed
keypoint, descriptor, and detector-score errors were 1.4e-7, 3.4e-6, and 1.6e-5;
the matcher score error was 4.1e-5. These figures check model conversion, not
calibration quality.
