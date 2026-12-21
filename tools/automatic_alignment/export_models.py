#!/usr/bin/env python3
"""Export and check standard ALIKED + LightGlue with local source and weights."""
# /// script
# requires-python = ">=3.11,<3.13"
# dependencies = ["torch==2.15.0", "torchvision==0.29.2", "onnx==1.23.2", "onnxruntime==1.32.0", "onnxscript==0.7.2", "numpy==2.4.6", "kornia", "opencv-python-headless"]
# ///
import argparse
import hashlib
import json
from pathlib import Path
import sys
import subprocess


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--aliked-source', required=True, type=Path)
    parser.add_argument('--lightglue-source', required=True, type=Path)
    parser.add_argument('--onnx-source', required=True, type=Path)
    parser.add_argument('--matcher-weights', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--size', type=int, default=512)
    parser.add_argument('--features', type=int, default=512)
    args = parser.parse_args()
    if args.size < 64 or args.size % 32 or args.features < 3 or args.features > args.size ** 2:
        parser.error('size must be a multiple of 32 and features must fit the image')
    revisions = {
        'aliked': (args.aliked_source, '683d7c65197395c0b3f01ebe76e1084a27e73a65'),
        'lightglue': (args.lightglue_source, '5a650c444718caffc2669dc0094cde908f42dd73'),
        'lightglue_onnx': (args.onnx_source, 'd12b4ba1632f558234e3f084e1f3d8bdf9147890'),
    }
    for name, (directory, expected_revision) in revisions.items():
        actual = subprocess.check_output(['git', '-C', str(directory), 'rev-parse', 'HEAD'], text=True).strip()
        if actual != expected_revision:
            parser.error(f'{name} source revision {actual} must be {expected_revision}')
    import numpy as np
    import onnx
    import onnxruntime as ort
    import torch
    sys.path[:0] = [str(args.aliked_source), str(args.lightglue_source), str(args.onnx_source)]
    from nets.aliked import ALIKED
    import nets.blocks as blocks
    from lightglue.aliked import get_patches
    from lightglue_dynamo.models.lightglue import LightGlue
    blocks.with_compiled_get_patches = False
    blocks.get_patches_lg = get_patches
    # The upstream implementation calls this unconditionally, even on CPU.
    torch.cuda.synchronize = lambda: None
    extractor = ALIKED(model_name='aliked-n16', device='cpu', top_k=args.features).eval()

    class Extractor(torch.nn.Module):
        def __init__(self, model):
            super().__init__()
            self.model = model
        def forward(self, image):
            result = self.model(image)
            return result['keypoints'][0], result['descriptors'][0], result['scores'][0]

    extractor = Extractor(extractor).eval()
    matcher = LightGlue(str(args.matcher_weights), input_dim=128, filter_threshold=0.05).eval()
    args.output.mkdir(parents=True, exist_ok=True)
    extractor_path = args.output / 'aliked.onnx'
    matcher_path = args.output / 'lightglue.onnx'
    torch.manual_seed(7)
    image = torch.rand(1, 3, args.size, args.size)
    points = torch.rand(2, args.features, 2) * 2 - 1
    descriptors = torch.nn.functional.normalize(torch.rand(2, args.features, 128), dim=-1)
    with torch.no_grad():
        torch.onnx.export(extractor, (image,), str(extractor_path), opset_version=20, external_data=False,
                          input_names=['image'], output_names=['keypoints', 'descriptors', 'scores'])
        torch.onnx.export(matcher, (points, descriptors), str(matcher_path), opset_version=20, external_data=False,
                          input_names=['keypoints', 'descriptors'], output_names=['matches', 'scores'])
        for path in (extractor_path, matcher_path):
            onnx.checker.check_model(str(path))
        es = ort.InferenceSession(str(extractor_path), providers=['CPUExecutionProvider'])
        ms = ort.InferenceSession(str(matcher_path), providers=['CPUExecutionProvider'])
        expected = extractor(image)
        actual = es.run(None, {'image': image.numpy()})
        # Top-k ties can reorder features between runtimes. Match by position
        # before comparing descriptors and scores; require a one-to-one match.
        original = [a.detach().numpy() for a in expected]
        if any(not np.isfinite(a).all() for a in actual):
            raise RuntimeError('extractor returned non-finite output')
        distances = np.linalg.norm(original[0][:, None, :] - actual[0][None, :, :], axis=2)
        indices = np.argmin(distances, axis=1)
        if len(set(indices.tolist())) != args.features or float(distances.min(axis=1).max()) > 1e-4:
            raise RuntimeError('extractor keypoints differ or are ambiguous')
        errors = [float(distances.min(axis=1).max()),
                  float(np.max(np.abs(original[1] - actual[1][indices]))),
                  float(np.max(np.abs(original[2] - actual[2][indices])))]
        if max(errors) > 1e-4:
            raise RuntimeError(f'extractor output mismatch: {errors}')
        reference = matcher(points, descriptors)
        actual_matches = ms.run(None, {'keypoints': points.numpy(), 'descriptors': descriptors.numpy()})
        if not np.array_equal(reference[0].numpy(), actual_matches[0]):
            raise RuntimeError('matcher indices differ')
        score_error = float(np.max(np.abs(reference[1].numpy() - actual_matches[1]))) if len(actual_matches[1]) else 0.0
        if score_error > 1e-4:
            raise RuntimeError(f'matcher scores differ: {score_error}')
    manifest = {'version': 1, 'variant': 'aliked-n16-lightglue', 'size': args.size,
                'features': args.features, 'onnxruntime': ort.__version__,
                'source_revisions': {name: revision for name, (_, revision) in revisions.items()},
                'extractor_sha256': digest(extractor_path), 'matcher_sha256': digest(matcher_path),
                'extractor_weights_sha256': digest(args.aliked_source / 'models/aliked-n16.pth'),
                'matcher_weights_sha256': digest(args.matcher_weights),
                'extractor_max_errors': errors, 'matcher_score_error': score_error,
                'keypoints': 'extractor normalized [-1,1]; matcher normalized by max image dimension'}
    (args.output / 'model_contract.json').write_text(json.dumps(manifest, indent=2) + '\n')
    print(json.dumps(manifest, indent=2))


if __name__ == '__main__':
    main()
