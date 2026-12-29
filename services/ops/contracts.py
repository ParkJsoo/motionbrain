"""Inputs describe recorded or simulated events. No executable command body."""
import re
from uuid import UUID
from typing import Annotated, Literal

from pydantic import AwareDatetime, BaseModel, ConfigDict, Field, StringConstraints, field_validator, model_validator

Identifier = Annotated[str, StringConstraints(pattern=r'^[A-Za-z0-9:_-]{1,120}$')]
Text = Annotated[str, StringConstraints(strip_whitespace=True, min_length=1, max_length=320,
                                        pattern=r'^[^\x00-\x1f]+$')]
CommandId = Annotated[str, StringConstraints(pattern=r'^[A-Za-z0-9_.:-]{1,128}$')]
Digest = Annotated[str, StringConstraints(pattern='^[0-9a-f]{64}$')]


class Input(BaseModel):
    model_config = ConfigDict(extra='forbid', allow_inf_nan=False)


class Device(Input):
    id: Identifier
    label: Text
    source: Literal['simulation', 'recording']


class Job(Input):
    device_id: Identifier
    title: Text


class Change(Input):
    version: int = Field(strict=True, ge=1, le=2147483647)


class Transition(Change):
    intervention: bool | None = Field(default=None, strict=True, exclude_if=lambda value: value is None)
    kind: Literal['assign', 'check', 'hold', 'start', 'succeed', 'fail', 'abort',
                  'skip', 'interrupt', 'recover', 'retry']
    reason: Text


class Stage(Change):
    kind: Literal['stage']
    name: Identifier
    decision: Text


class Evidence(Change):
    stage_id: int = Field(strict=True, gt=0, le=9223372036854775807)
    observed_at: AwareDatetime

    @field_validator('observed_at', mode='before')
    @classmethod
    def explicit_time(cls, value):
        # Reject unit guessing and sub-microsecond truncation before comparison.
        if not isinstance(value, str) or not re.fullmatch(
                r'[0-9]{4}-[0-9]{2}-[0-9]{2}T[0-9]{2}:[0-9]{2}:[0-9]{2}'
                r'(?:\.[0-9]{1,6})?(?:Z|[+-][0-9]{2}:[0-9]{2})', value):
            raise ValueError('expected timestamp with explicit timezone and microsecond precision')
        return value

    @model_validator(mode='after')
    def postgres_offset(self):
        if abs(self.observed_at.utcoffset().total_seconds()) >= 16 * 3600:
            raise ValueError('unsupported timestamp offset')
        return self


class Detection(Input):
    sourceFrameId: Identifier
    detectionSourceFrameId: Identifier
    modelSha256: Digest
    imageSha256: Digest
    controlEligible: Literal[False]
    pillarSource: Identifier


class Observation(Evidence):
    kind: Literal['observation']
    camera: Literal['side', 'near']
    frame_id: Identifier
    image_sha256: Digest
    detection: Detection | None = None

    @model_validator(mode='after')
    def validate_source(self):
        d = self.detection
        if d and (self.camera != 'side' or d.sourceFrameId != self.frame_id
                  or d.detectionSourceFrameId != self.frame_id or d.imageSha256 != self.image_sha256):
            raise ValueError('mismatched detection')
        return self


class Frames(Input):
    side: int = Field(strict=True, gt=0, le=9223372036854775807)
    near: int = Field(strict=True, gt=0, le=9223372036854775807)


class Command(Evidence):
    frames: Frames | None = Field(default=None, exclude_if=lambda value: value is None)
    kind: Literal['command']
    command_id: CommandId
    phase: Literal['pending', 'validating', 'dispatching', 'not_sent', 'known_terminal', 'outcome_unknown']


class Output(Evidence):
    kind: Literal['output']
    command_id: CommandId
    response_received: bool = Field(strict=True)
    five_axes_off: bool | None = Field(strict=True)
    mechanical_stop: bool | None = Field(strict=True)
    scene_stable: bool | None = Field(strict=True)


Event = Annotated[Transition | Stage | Observation | Command | Output, Field(discriminator='kind')]


class Claim(Input):
    kind: Literal['claim']
    mode: Literal['manual', 'automatic', 'local']


class Jog(Input):
    kind: Literal['jog']
    axis: int = Field(strict=True, ge=1, le=5)
    direction: Annotated[int, Field(strict=True, ge=-1, le=-1)] | Annotated[int, Field(strict=True, ge=1, le=1)]


class Switch(Input):
    kind: Literal['arm', 'stop', 'disarm', 'release', 'cycle', 'intervene']


class SimulationRequest(Input):
    console_id: UUID
    action: Annotated[Claim | Jog | Switch, Field(discriminator='kind')]
