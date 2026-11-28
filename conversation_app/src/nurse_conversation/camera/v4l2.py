"""Head camera snapshot.  Coupling: V4L2 device via the ffmpeg binary.

Implements ports.CameraPort.

The Orbbec Gemini 335 color stream is MJPG, so one frame is already a JPEG:
  ffmpeg -hide_banner -loglevel error -f v4l2 -input_format mjpeg
         -video_size {width}x{height} -i {device} -frames:v 1 -c:v copy -f mjpeg -
run with asyncio.create_subprocess_exec, 5 s timeout. A non-zero exit
(device missing, or busy because the VR camera dataflow holds it), a timeout
or empty output raises CameraUnavailable with ffmpeg's stderr. The first
frames after opening may be dark; skip with `-ss 0.3` before -frames:v.

Only one capture runs at a time (asyncio.Lock); a second caller waits.
"""

import asyncio

from ..ports import CameraUnavailable


class V4l2Camera:
    def __init__(self, device: str, width: int, height: int) -> None:
        self.device = device
        self.size = f"{width}x{height}"
        self.lock = asyncio.Lock()

    async def capture_jpeg(self) -> bytes:
        async with self.lock:
            try:
                process = await asyncio.create_subprocess_exec(
                    "ffmpeg",
                    "-hide_banner",
                    "-loglevel",
                    "error",
                    "-f",
                    "v4l2",
                    "-input_format",
                    "mjpeg",
                    "-video_size",
                    self.size,
                    "-i",
                    self.device,
                    "-ss",
                    "0.3",
                    "-frames:v",
                    "1",
                    "-c:v",
                    "copy",
                    "-f",
                    "mjpeg",
                    "-",
                    stdout=asyncio.subprocess.PIPE,
                    stderr=asyncio.subprocess.PIPE,
                )
            except OSError as exc:
                raise CameraUnavailable(str(exc)) from exc
            output = asyncio.create_task(process.communicate())
            try:
                async with asyncio.timeout(5):
                    jpeg, errors = await asyncio.shield(output)
            except (TimeoutError, asyncio.CancelledError) as exc:
                if process.returncode is None:
                    process.kill()
                _, errors = await output
                if isinstance(exc, asyncio.CancelledError):
                    raise
                raise CameraUnavailable(
                    f"ffmpeg timed out: {errors.decode(errors='replace').strip()}"
                ) from exc
            if process.returncode or not jpeg:
                raise CameraUnavailable(
                    errors.decode(errors="replace").strip() or "ffmpeg returned no frame"
                )
            return jpeg
