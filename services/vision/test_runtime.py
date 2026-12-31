"""Failures that arrive after HTTP cancellation must still close admission."""
import asyncio
import threading
import unittest
from unittest.mock import AsyncMock, Mock, patch

from services.vision.runtime import DetectorBusy, InferenceFailed, ModelUnavailable, Runtime, Status


class RuntimeTests(unittest.IsolatedAsyncioTestCase):
    async def test_native_failure_after_cancellation(self):
        entered, finish = threading.Event(), threading.Event()

        def fail(*args):
            entered.set()
            finish.wait(3)
            raise RuntimeError('private')

        engine = Mock()
        engine.predict.side_effect = fail
        runtime = Runtime(lambda: engine)
        read = AsyncMock(return_value=b'data')

        async def submit():
            return await runtime.detect(read, 'image/jpeg', 'frame', True)

        task = asyncio.create_task(submit())
        try:
            self.assertTrue(await asyncio.to_thread(entered.wait, 2))
            task.cancel()
            with self.assertRaises(asyncio.CancelledError):
                await task
            with self.assertRaises(DetectorBusy):
                await submit()
        finally:
            finish.set()
        async with asyncio.timeout(2):
            while runtime.status is Status.BUSY:
                await asyncio.sleep(.005)
        self.assertIs(runtime.status, Status.FAILED)
        with self.assertRaises(ModelUnavailable):
            await submit()
        read.assert_awaited_once()
        engine.predict.assert_called_once()

    async def test_executor_failure_closes_admission(self):
        runtime = Runtime(Mock)
        with patch.object(asyncio.get_running_loop(), 'run_in_executor', side_effect=RuntimeError):
            with self.assertRaises(InferenceFailed):
                await runtime.detect(AsyncMock(return_value=b'data'), 'image/jpeg', 'frame', True)
        self.assertIs(runtime.status, Status.FAILED)
        with self.assertRaises(ModelUnavailable):
            runtime.ensure_available()

    async def test_shutdown_during_upload_never_dispatches(self):
        engine = Mock()
        runtime = Runtime(lambda: engine)

        async def read():
            runtime.close()
            return b'data'

        with self.assertRaises(ModelUnavailable):
            await runtime.detect(read, 'image/jpeg', 'frame', True)
        engine.predict.assert_not_called()
        self.assertIs(runtime.status, Status.STOPPED)
