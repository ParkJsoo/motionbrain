FROM ubuntu:24.04
ENV DEBIAN_FRONTEND=noninteractive \
    PATH="/opt/venv/bin:$PATH" \
    PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1 \
    OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
    VISION_MODEL_DIR=/model VISION_ENGINE=ort-cpu
WORKDIR /app
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-venv ca-certificates libglib2.0-0t64 libgomp1 libstdc++6 \
    && rm -rf /var/lib/apt/lists/* && python3 -m venv /opt/venv
COPY services/vision/requirements.txt .
RUN pip install --no-cache-dir --only-binary=:all: -r requirements.txt && pip check
COPY learning/__init__.py learning/yolo_runtime.py learning/robot_yolo.py learning/robot_yolo_tracking.py learning/yolo_tracking.py learning/pink_prism_height.py ./learning/
COPY services/vision/api.py services/vision/contracts.py services/vision/runtime.py \
     services/vision/engine.py services/vision/model.py services/vision/pipeline.py ./services/vision/
USER 10001:10001
EXPOSE 8000
HEALTHCHECK --interval=10s --timeout=4s --start-period=20s --retries=3 \
    CMD ["python", "-c", "import urllib.request; urllib.request.urlopen('http://127.0.0.1:8000/readyz', timeout=2).close()"]
CMD ["uvicorn", "services.vision.api:app", "--host", "0.0.0.0", "--port", "8000", "--workers", "1", "--no-access-log", "--no-proxy-headers"]
