"""One event loop owns admission. Only native inference runs in a worker."""
import asyncio
from collections.abc import Awaitable, Callable
from enum import Enum
import logging

from .contracts import Detection, ModelInfo
from .engine import Engine
from .pipeline import InvalidImage, TooManyDetections

log = logging.getLogger('uvicorn.error')


class Status(str, Enum):
    STARTUP_FAILED = 'startup_failed'
    READY = 'ready'
    BUSY = 'busy'
    FAILED = 'inference_failed'
    STOPPED = 'stopped'


class ModelUnavailable(Exception):
    def __init__(self, status: Status):
        super().__init__(status.value)
        self.status = status


class DetectorBusy(Exception):
    pass


class InferenceFailed(Exception):
    pass


class Runtime:
    def __init__(self, loader: Callable[[], Engine]):
        self._engine: Engine | None = None
        try:
            self._engine = loader()
            self.status = Status.READY
        except Exception as exc:
            self.status = Status.STARTUP_FAILED
            log.error('Vision model not ready (%s)', type(exc).__name__)

    def close(self) -> None:
        self.status = Status.STOPPED
        self._engine = None

    def ensure_available(self) -> Engine:
        if self._engine is None:
            raise ModelUnavailable(self.status)
        return self._engine

    @property
    def info(self) -> ModelInfo:
        return self.ensure_available().info

    async def detect(self, read: Callable[[], Awaitable[bytes]], mime: str,
                     frame_id: str, preview: bool) -> Detection:
        engine = self.ensure_available()
        if self.status is Status.BUSY:
            raise DetectorBusy
        self.status = Status.BUSY
        try:
            raw = await read()
            if self.status is Status.STOPPED:
                raise ModelUnavailable(self.status)
        except BaseException:
            # Uploads can be cancelled before any native work is submitted.
            if self.status is Status.BUSY:
                self.status = Status.READY
            raise

        try:
            future = asyncio.get_running_loop().run_in_executor(
                None, engine.predict, raw, mime, frame_id, preview)
        except Exception as exc:
            self._fail(exc)
            raise InferenceFailed from None

        # Cancelling the HTTP task cannot interrupt a running native call.
        future.add_done_callback(self._completed)
        try:
            return await asyncio.shield(future)
        except (InvalidImage, TooManyDetections):
            raise
        except Exception:
            raise InferenceFailed from None

    def _completed(self, future: asyncio.Future[Detection]) -> None:
        error = None if future.cancelled() else future.exception()
        if self.status is Status.STOPPED:
            return
        if error is None or isinstance(error, (InvalidImage, TooManyDetections)):
            self.status = Status.READY
        else:
            self._fail(error)

    def _fail(self, error: BaseException) -> None:
        self._engine = None
        self.status = Status.FAILED
        log.error('Vision inference failed (%s)', type(error).__name__)
