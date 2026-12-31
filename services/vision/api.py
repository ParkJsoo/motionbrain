"""Loopback-only observation API. A busy model never queues another image."""
import asyncio
from contextlib import asynccontextmanager
import os
from pathlib import Path
from typing import Annotated

from fastapi import FastAPI, Header, HTTPException, Request
from fastapi.responses import JSONResponse
from starlette.requests import ClientDisconnect

from .contracts import Detection, FrameId, Health, ModelInfo, Readiness
from .engine import Engine
from .pipeline import InvalidImage, TooManyDetections
from .runtime import DetectorBusy, InferenceFailed, ModelUnavailable, Runtime, Status

MAX_BYTES = 8 * 1024 * 1024
READ_TIMEOUT = 5


def load_engine():
    return Engine(Path(os.environ['VISION_MODEL_DIR']), os.environ.get('VISION_ENGINE', 'ort-cpu'))


async def read_image(request: Request) -> bytes:
    if request.headers.get('content-encoding', 'identity') != 'identity':
        raise HTTPException(415, 'unsupported_encoding')
    length = request.headers.get('content-length')
    if length is not None:
        if not length.isascii() or not length.isdecimal() or len(length) > 12:
            raise HTTPException(400, 'invalid_length')
        if int(length) > MAX_BYTES:
            raise HTTPException(413, 'frame_too_large')
    body = bytearray()
    try:
        async with asyncio.timeout(READ_TIMEOUT):
            async for chunk in request.stream():
                if len(body) + len(chunk) > MAX_BYTES:
                    raise HTTPException(413, 'frame_too_large')
                body.extend(chunk)
    except TimeoutError:
        raise HTTPException(408, 'upload_timeout') from None
    except ClientDisconnect:
        raise HTTPException(400, 'upload_aborted') from None
    if not body or (length is not None and len(body) != int(length)):
        raise HTTPException(400, 'incomplete_frame')
    return bytes(body)


def create_app(loader=load_engine):
    @asynccontextmanager
    async def lifespan(app):
        app.state.runtime = Runtime(loader)
        try:
            yield
        finally:
            app.state.runtime.close()

    app = FastAPI(title='MotionBrain Vision', version='1.0.0', lifespan=lifespan,
                  docs_url=None, redoc_url=None)

    @app.exception_handler(ModelUnavailable)
    async def unavailable(request: Request, exc: ModelUnavailable):
        return JSONResponse({'detail': 'model_unavailable', 'reason': exc.status.value}, status_code=503)

    @app.get('/healthz', response_model=Health)
    async def health():
        return {'alive': True}

    @app.get('/readyz', response_model=Readiness)
    async def ready():
        runtime: Runtime = app.state.runtime
        runtime.ensure_available()
        return Readiness(ready=True, busy=runtime.status is Status.BUSY)

    @app.get('/v1/model', response_model=ModelInfo)
    async def model():
        return app.state.runtime.info

    @app.post('/v1/detect', response_model=Detection, openapi_extra={'requestBody': {
        'required': True, 'content': {mime: {'schema': {'type': 'string', 'format': 'binary'}}
                                       for mime in ('image/png', 'image/jpeg')}}})
    async def detect(request: Request, x_frame_id: Annotated[FrameId, Header()],
            x_frame_profile: Annotated[str | None, Header()] = None):
        runtime: Runtime = app.state.runtime
        runtime.ensure_available()
        if (len(request.headers.getlist('x-frame-profile')) > 1
                or x_frame_profile not in (None, 'external-preview-v1')):
            raise HTTPException(400, 'invalid_frame_profile')
        mime = request.headers.get('content-type', '').lower()
        if mime not in ('image/png', 'image/jpeg'):
            raise HTTPException(415, 'expected_png_or_jpeg')
        if len(request.headers.getlist('x-frame-id')) != 1:
            raise HTTPException(400, 'ambiguous_frame_id')
        try:
            return await runtime.detect(lambda: read_image(request), mime, x_frame_id, x_frame_profile is not None)
        except DetectorBusy:
            raise HTTPException(429, 'detector_busy') from None
        except TooManyDetections:
            raise HTTPException(422, 'too_many_detections') from None
        except InvalidImage:
            raise HTTPException(422, 'invalid_frame') from None
        except InferenceFailed:
            raise HTTPException(503, 'inference_failed') from None

    return app


app = create_app()
