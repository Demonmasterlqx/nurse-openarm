"""Caregiver notification over HTTP.  Coupling: network.

Implements ports.CaregiverPort.

POST {url} with JSON {"call_id", "reason", "urgency", "created_at",
"robot": ROBOT_NAME} and header "Authorization: Bearer {token}" when a token
is set. 2xx within 5 s counts as delivered; anything else (status, timeout,
connection error) raises CaregiverUnreachable with the cause. No retry: the
UI banner and the model's spoken reply already tell people the call failed.
Use httpx.AsyncClient.
"""

import asyncio
from dataclasses import asdict

import httpx

from ..ports import CaregiverCall, CaregiverUnreachable


class WebhookCaregiver:
    def __init__(self, url: str, token: str, robot_name: str) -> None:
        self.url, self.robot = url, robot_name
        self.client = httpx.AsyncClient(
            headers={"Authorization": f"Bearer {token}"} if token else {}
        )

    async def notify(self, call: CaregiverCall) -> None:
        try:
            async with asyncio.timeout(5):
                response = await self.client.post(
                    self.url, json=dict(asdict(call), robot=self.robot)
                )
                response.raise_for_status()
        except (httpx.HTTPError, TimeoutError) as exc:
            raise CaregiverUnreachable(str(exc) or "webhook timed out") from exc

    async def close(self) -> None:
        await self.client.aclose()
