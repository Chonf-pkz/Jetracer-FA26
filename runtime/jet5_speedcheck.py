"""Compare JetRacer 5 detector latency on recorded images without opening hardware."""
import argparse
from pathlib import Path
import statistics
import time

import cv2
import onnxruntime as ort


def benchmark(path, images, threads):
    options = ort.SessionOptions()
    options.intra_op_num_threads = threads
    options.inter_op_num_threads = 1
    session = ort.InferenceSession(str(path), sess_options=options,
                                   providers=['CPUExecutionProvider'])
    inp = session.get_inputs()[0]
    from camera_only.training.src.camera_signs import _letterbox
    frames = [_letterbox(image, inp.shape[3], inp.shape[2])[0] for image in images]
    session.run(None, {inp.name: frames[0]})
    elapsed = []
    for frame in frames:
        start = time.monotonic()
        session.run(None, {inp.name: frame})
        elapsed.append(1000 * (time.monotonic() - start))
    print('{} threads={} median={:.0f}ms max={:.0f}ms'.format(
        path.name, threads, statistics.median(elapsed), max(elapsed)), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('models', type=Path, nargs='+')
    args = parser.parse_args()
    cv2.setNumThreads(1)
    frames = [cv2.imread(str(path)) for path in sorted(Path('demo').glob('*.jpg'))]
    if not frames or any(frame is None for frame in frames):
        parser.error('Expected readable demo images in the installed bundle')
    for path in args.models:
        for threads in (2, 4):
            benchmark(path, frames, threads)


if __name__ == '__main__':
    main()
