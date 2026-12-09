import asyncio
from io import BytesIO
from types import SimpleNamespace

from PIL import Image

from nurse_conversation.captures import CaptureLog
from nurse_conversation.event_bus import EventBus
from nurse_conversation.robot.camera_client import CameraClient
from nurse_conversation.robot.ros import RosBridge
from nurse_conversation.tools.camera import Camera


async def main():
    bridge = RosBridge(asyncio.get_running_loop())
    try:
        camera = CameraClient(bridge, '/head_camera/color/image_raw/compressed')
        async with asyncio.timeout(8):
            while camera.latest is None:
                await asyncio.sleep(0.05)

        async def inspect(jpeg, question):
            with Image.open(BytesIO(jpeg)) as frame:
                frame.load()
                assert frame.format == 'JPEG' and frame.size == (1280, 720)
            print(f'Camera tool attached {len(jpeg)} JPEG bytes, 1280x720')

        ctx = SimpleNamespace(camera=camera, bus=EventBus(), captures=CaptureLog(), attach_image=inspect)
        result = await Camera()(ctx, question='并发取帧验证')
        assert result['status'] == 'captured'
        print(result)
    finally:
        bridge.shutdown()


asyncio.run(main())
