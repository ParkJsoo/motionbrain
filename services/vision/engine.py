"""Single-frame inference. No stream state, camera access or HTTP dependencies."""
from pathlib import Path
import time

from learning import robot_yolo as yolo

from .contracts import MAX_BOXES, Detection, ModelInfo, Timing
from .model import OnnxModel
from .pipeline import decode_image, postprocess


def elapsed(start: int, end: int) -> float:
    return round((end - start) / 1_000_000, 3)


class Engine:
    def __init__(self, directory: Path, engine: str):
        self.model = OnnxModel(directory, engine)

    @property
    def info(self) -> ModelInfo:
        return self.model.info

    def predict(self, raw: bytes, content_type: str, frame_id: str, preview: bool = False) -> Detection:
        start = time.perf_counter_ns()
        image, size = decode_image(raw, content_type, preview)
        tensor = yolo.blob(image)
        prepared = time.perf_counter_ns()
        output = self.model.forward(tensor)
        inferred = time.perf_counter_ns()
        observations = postprocess(image, output, size, max_boxes=MAX_BOXES)
        image_hash = yolo.sha(raw)
        crop_hash = yolo.sha(image.tobytes())
        done = time.perf_counter_ns()
        timing = Timing(preprocess=elapsed(start, prepared), inference=elapsed(prepared, inferred),
                        postprocess=elapsed(inferred, done), total=elapsed(start, done))
        return Detection(
            sourceFrameId=frame_id, detectionSourceFrameId=frame_id, imageSha256=image_hash,
            cropSha256=crop_hash, imageSize=size, modelSha256=self.info.modelSha256,
            boxes=tuple(observations.boxes), pillarSource=observations.source, pillar=observations.pillar,
            controlEligible=False, timingMs=timing)
