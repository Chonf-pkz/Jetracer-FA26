import tempfile
import unittest
from pathlib import Path

import numpy as np
import torch


class TrainingModelsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.original_threads = torch.get_num_threads()
        torch.set_num_threads(2)

    @classmethod
    def tearDownClass(cls):
        torch.set_num_threads(cls.original_threads)

    def test_pretrained_backbone_can_warm_up_without_bn_updates(self):
        from training.models import build_model
        from training.train import configure_backbone
        model = build_model("mobilenet_v3_small", pretrained=False)
        model.train()
        configure_backbone(model, trainable=False)
        self.assertFalse(any(p.requires_grad for p in model.features.parameters()))
        self.assertFalse(any(layer.training for layer in model.features.modules() if isinstance(layer, torch.nn.BatchNorm2d)))
        self.assertTrue(all(p.requires_grad for p in model.head.parameters()))
        configure_backbone(model, trainable=True)
        self.assertTrue(all(p.requires_grad for p in model.features.parameters()))

    def test_shapes_and_bounded_steering(self):
        from training.models import build_model
        for name, shape, expected in [
            ("pilotnet", (1, 3, 66, 200), (1, 1)),
            ("mobilenet_v3_small", (1, 3, 96, 256), (1, 1)),
            ("lane_segmentation", (1, 3, 96, 256), (1, 1, 96, 256)),
        ]:
            model = build_model(name, pretrained=False).eval()
            with torch.no_grad():
                result = model(torch.randn(*shape))
            self.assertEqual(tuple(result.shape), expected)
            if name != "lane_segmentation":
                self.assertLessEqual(result.abs().max().item(), 1.)

    def test_mobilenet_head_keeps_spatial_position(self):
        from training.models import build_model
        model = build_model("mobilenet_v3_small", pretrained=False)
        self.assertFalse(any(isinstance(layer, torch.nn.AdaptiveAvgPool2d) and layer.output_size in [1, (1, 1)] for layer in model.head.modules()))
        self.assertGreater(next(layer for layer in model.head.modules() if isinstance(layer, torch.nn.Linear)).in_features, 64)

    def test_export_fixed_contract_and_numerical_agreement(self):
        from training.export import export_model
        from training.models import build_model
        import json
        import onnxruntime as ort
        for name in ("pilotnet", "mobilenet_v3_small", "lane_segmentation"):
            with self.subTest(model=name), tempfile.TemporaryDirectory() as folder:
                model = build_model(name, pretrained=False).eval()
                manifest = export_model(model, name, Path(folder), training={"pretrained": False, "split_sha256": "test"})
                self.assertEqual(manifest["input_name"], "input")
                self.assertEqual(manifest["output_name"], "mask_logits" if name == "lane_segmentation" else "steering")
                shape = [1, 3, 66, 200] if name == "pilotnet" else [1, 3, 96, 256]
                saved = json.loads((Path(folder) / "manifest.json").read_text())
                self.assertEqual(len(saved["onnx_sha256"]), 64)
                self.assertIn("ir_version", saved["export_validation"])
                session = ort.InferenceSession(str(Path(folder) / "model.onnx"), providers=["CPUExecutionProvider"])
                self.assertEqual(session.get_inputs()[0].shape, shape)
                value = np.random.default_rng(1).normal(size=shape).astype(np.float32)
                with torch.no_grad():
                    expected = model(torch.from_numpy(value)).numpy()
                np.testing.assert_allclose(session.run(None, {"input": value})[0], expected, atol=2e-5)


if __name__ == "__main__":
    unittest.main()
