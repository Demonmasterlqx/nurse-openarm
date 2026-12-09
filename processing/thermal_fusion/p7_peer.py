import asyncio
import json
from pathlib import Path
import ssl
from urllib.request import Request, urlopen

from aiortc import RTCConfiguration, RTCPeerConnection, RTCSessionDescription


async def main():
    ca = Path(__file__).resolve().parents[2] / 'vr_teleop/config/tls/root.crt'
    peer = RTCPeerConnection(RTCConfiguration(iceServers=[]))
    try:
        peer.createDataChannel('xr', ordered=False, maxRetransmits=0)
        video = peer.addTransceiver('video', direction='recvonly')
        await peer.setLocalDescription(await peer.createOffer())
        request = Request('https://localhost:8443/offer', headers={'Content-Type': 'application/json'},
                          data=json.dumps({'sdp': peer.localDescription.sdp}).encode())
        with urlopen(request, context=ssl.create_default_context(cafile=str(ca)), timeout=20) as response:
            answer = json.load(response)
        await peer.setRemoteDescription(RTCSessionDescription(**answer))
        for codec in answer['sdp'].splitlines():
            if codec.startswith('a=rtpmap:'):
                print(codec)
        for _ in range(30):
            frame = await asyncio.wait_for(video.receiver.track.recv(), timeout=8)
            assert (frame.width, frame.height) == (1280, 720)
        print('WebRTC peer decoded 30 live 1280x720 frames')
    finally:
        await peer.close()


asyncio.run(main())
