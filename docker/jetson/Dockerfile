# Jetson Nano runtime image for live_inference.ipynb.
#
# Matches the reference car: JetPack 4.5.1 (L4T R32.5.x), Python 3.6.
# The host must run L4T R32.5.x too: CUDA, cuDNN, TensorRT and the NVIDIA
# GStreamer camera plugins are mounted from the host by `--runtime nvidia`.
#
# Build (from the repo root; on a PC this uses arm64 emulation):
#   docker buildx build --platform linux/arm64 -f docker/jetson/Dockerfile -t jetracer-runtime:r32.5 --load .
# Run on the car: docker/jetson/run.sh

FROM nvcr.io/nvidia/l4t-base:r32.5.0

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    PYTHONUNBUFFERED=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    PIP_NO_CACHE_DIR=1 \
    OPENBLAS_CORETYPE=ARMV8
# OPENBLAS_CORETYPE: numpy 1.19.5 dies with "Illegal instruction" on the Nano without it.

# NVIDIA's L4T apt repo provides the same OpenCV 4.1.1 (with GStreamer) as the car.
# build-essential/python3-dev/libffi-dev only build wheels that have no
# aarch64 + Python 3.6 binary on PyPI; they are purged after pip install.
# The 2021 base image has outdated CA certificates, so refresh them from Ubuntu
# before talking to NVIDIA's HTTPS apt repo.
ADD https://repo.download.nvidia.com/jetson/jetson-ota-public.asc /etc/apt/trusted.gpg.d/jetson-ota-public.asc
RUN apt-get update \
 && apt-get install -y --no-install-recommends ca-certificates \
 && update-ca-certificates \
 && chmod 644 /etc/apt/trusted.gpg.d/jetson-ota-public.asc \
 && echo "deb https://repo.download.nvidia.com/jetson/common r32.5 main" > /etc/apt/sources.list.d/nvidia-l4t-apt-source.list \
 && apt-get update \
 && apt-get install -y --no-install-recommends \
        python3 python3-pip python3-setuptools python3-wheel \
        libopencv-python \
        python3-matplotlib python3-pil \
        gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
        libopenblas-base i2c-tools git ca-certificates \
        build-essential python3-dev libffi-dev \
 && rm -rf /var/lib/apt/lists/*

# Same pip as the car (21.x is the last line that supports Python 3.6).
# Ubuntu's pip 9 crashes on PIP_NO_CACHE_DIR=1, so unset it for this one call.
RUN env -u PIP_NO_CACHE_DIR python3 -m pip install --no-cache-dir --upgrade pip==21.1.2
# Adafruit packages ship as sdists whose setup_requires would fetch the newest
# setuptools_scm (Python 3.7+ only); preinstall the last Python 3.6 versions.
RUN python3 -m pip install --no-deps \
        setuptools==59.6.0 setuptools_scm==6.4.2 tomli==1.2.3 wheel==0.37.1 \
        packaging==20.9 pyparsing==2.2.0 \
 && python3 -m pip install --no-deps --no-build-isolation cffi==1.14.5 pycparser==2.20

COPY requirements-nano.lock /tmp/requirements-nano.lock
# --no-build-isolation: build sdists with the Python 3.6 tools installed above.
RUN python3 -m pip install --no-deps --no-build-isolation -r /tmp/requirements-nano.lock \
 && python3 -m pip check \
 && git clone https://github.com/NVIDIA-AI-IOT/jetcam /opt/jetcam \
 && git -C /opt/jetcam checkout 508ff3a \
 && python3 -m pip install --no-deps /opt/jetcam \
 && git clone https://github.com/NVIDIA-AI-IOT/jetracer /opt/jetracer \
 && git -C /opt/jetracer checkout 5809b00 \
 && python3 -m pip install --no-deps /opt/jetracer \
 && jupyter nbextension enable --py --sys-prefix widgetsnbextension \
 && apt-get purge -y build-essential python3-dev libffi-dev \
 && apt-get autoremove -y \
 && rm -rf /var/lib/apt/lists/* /tmp/requirements-nano.lock

# Fail the build early if a pinned library cannot be imported. Hardware
# modules (adafruit_servokit, board) need the real car, so they are checked at run time.
RUN python3 -c "import re, numpy, cv2, onnxruntime, traitlets, ipywidgets, matplotlib, jetcam; \
print('numpy', numpy.__version__, '| cv2', cv2.__version__, '| onnxruntime', onnxruntime.__version__); \
assert re.search(r'GStreamer:\s+YES', cv2.getBuildInformation()), 'OpenCV without GStreamer'"

WORKDIR /workspace
EXPOSE 8889

# Classic Jupyter Notebook: ipywidgets 7 work without building JupyterLab extensions.
# Port 8889 so it does not clash with the host's own Jupyter on 8888.
CMD ["jupyter", "notebook", "--ip=0.0.0.0", "--port=8889", "--no-browser", "--allow-root", "--notebook-dir=/workspace"]
