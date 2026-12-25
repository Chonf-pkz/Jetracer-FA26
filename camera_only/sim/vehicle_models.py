"""Use the real JetRacer 5 ONNX pair in the continuous simulator. No hardware."""
import hashlib
from pathlib import Path

import cv2

from runtime.jet5_preview import Preview, filtered_boxes
from runtime.jet5_policy import Fusion, color, red_disk

MODELS = Path('.local/jet5-preview-verify/models')


class Models:
    def __init__(self, root=MODELS):
        self.net = Preview(root, 'cpu')
        # Constrain CPU parallelism in simulation only. Reuse the manifest
        # preprocessing and calibration, including the verified ONNX digest.
        import onnxruntime as ort
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 1
        opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_EXTENDED
        self.net.lane._session = ort.InferenceSession(str(root/'mobilenet_v3_small/model.onnx'),
            sess_options=opts, providers=['CPUExecutionProvider'])
        self.hashes = {'lane':self.net.lane.identity['onnx_sha256'],
                       'signals':hashlib.sha256((root/'jet5-signals.onnx').read_bytes()).hexdigest()}
        expected = ('e7846e333cd547bbbdf0455a66c8c86f5551916cdc163477dc6c27c91afc11c7',
                    'd226d7f8e7919a68694d754f86ccaaf1f12f4740aac22f82624df35ce00f52b0')
        if tuple(self.hashes.values())!=expected:
            raise ValueError('Expected JetRacer 5 MobileNet v1 and the seven-class detector')

    def lane(self, rgb):
        return self.net.lane.predict(cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR))['steering']

    def detect(self, rgb):
        bgr = cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)
        raw = self.net.signs.detect(bgr)
        return raw, filtered_boxes(bgr,raw,self.net.thresholds)
