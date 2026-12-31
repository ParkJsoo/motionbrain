"""Wire contract for the observation-only v1 endpoints."""
from typing import Annotated, Literal, Self

from pydantic import BaseModel, ConfigDict, Field, NonNegativeFloat, PositiveFloat, model_validator

MAX_BOXES = 64
PillarSource = Literal['missing', 'ambiguous_or_rejected', 'yolo', 'yolo_color']
FrameId = Annotated[str, Field(min_length=1, max_length=120, pattern=r'^[A-Za-z0-9_:-]+$')]
Digest = Annotated[str, Field(pattern=r'^[0-9a-f]{64}$')]
External = tuple[Literal[1920], Literal[1080]]
Preview = tuple[Literal[640], Literal[480]]
Crop = tuple[Literal[640], Literal[640]]
Probability = Annotated[float, Field(ge=0, le=1)]


class Response(BaseModel):
    model_config = ConfigDict(extra='forbid', allow_inf_nan=False, frozen=True)


class Health(Response):
    alive: Literal[True]


class Readiness(Response):
    ready: Literal[True]
    busy: bool


class ModelInfo(Response):
    modelSha256: Digest
    graphSha256: Digest
    provider: Literal['CPUExecutionProvider', 'CoreMLExecutionProvider']
    runtime: str
    opencv: str
    classes: tuple[Literal['pink_pillar'], Literal['gripper']]
    externalSize: External
    previewSize: Preview
    cropXYXY: tuple[int, int, int, int]
    inputSize: Crop
    cutoff: Probability
    nms: Probability
    pipeline: Literal['single-frame-v1']
    controlEligible: Literal[False]


class Box(Response):
    label: Literal['pink_pillar', 'gripper']
    score: Probability
    xywh: tuple[NonNegativeFloat, NonNegativeFloat, PositiveFloat, PositiveFloat]


class Timing(Response):
    preprocess: NonNegativeFloat
    inference: NonNegativeFloat
    postprocess: NonNegativeFloat
    total: NonNegativeFloat


class Detection(Response):
    sourceFrameId: FrameId
    detectionSourceFrameId: FrameId
    imageSha256: Digest
    cropSha256: Digest
    imageSize: External | Preview | Crop
    modelSha256: Digest
    boxes: tuple[Box, ...] = Field(max_length=MAX_BOXES)
    pillarSource: PillarSource
    pillar: Box | None
    controlEligible: Literal[False]
    timingMs: Timing

    @model_validator(mode='after')
    def check_frame(self) -> Self:
        if self.sourceFrameId != self.detectionSourceFrameId:
            raise ValueError('frame identity mismatch')
        if (self.pillar is not None) != (self.pillarSource in ('yolo', 'yolo_color')):
            raise ValueError('pillar source mismatch')
        boxes = self.boxes
        if self.pillar is not None:
            if self.pillar.label != 'pink_pillar' or not any(b.label == 'pink_pillar' for b in boxes):
                raise ValueError('missing pillar candidate')
            boxes += (self.pillar,)
        width, height = self.imageSize
        for box in boxes:
            x, y, w, h = box.xywh
            if x + w > width or y + h > height:
                raise ValueError('box outside frame')
        return self
