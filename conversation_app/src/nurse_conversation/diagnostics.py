"""Terminal view of final dialogue and operator events. Never dump provider objects."""

import logging
from time import monotonic

from . import events
from .dialogue_log.privacy import public_text, secrets
from .ports import DANCES

LOG = logging.getLogger(__name__)
NAMES = {
    "wave": "挥手", "salute": "敬礼", "hug": "环抱演示", "dance": "舞蹈", "perform_taiji": "太极云手",
    "move_arm": "手臂定位", "pose_home": "休息姿态", "pose_hands_up": "举手",
    "set_face_expression": "屏幕表情", "camera": "观察", "cancel_motion": "取消动作",
    "get_robot_state": "机器人状态", "get_task_status": "任务查询", "speak": "腾讯 TTS",
    "remember": "记忆写入", "forget": "记忆删除", "call_caregiver": "护理呼叫",
    **{f"dance_{number}": title for number, title in DANCES.items()},
}
OUTCOMES = {
    "accepted": "已受理", "submitted": "已提交", "rejected": "已拒绝", "busy": "忙碌",
    "canceled": "已取消", "cancel_rejected": "拒绝取消", "unconfirmed": "未确认",
    "unavailable": "不可用", "failed": "失败", "spoken": "播放完成", "interrupted": "已打断",
    "captured": "已取图", "remembered": "已保存", "forgotten": "已删除", "unknown_fact": "未找到",
    "idle": "空闲", "executing": "执行中", "offline": "离线", "stopping": "停止中",
    "none": "无任务", "running": "执行中", "succeeded": "完成", "starting": "启动中",
    "pending": "等待反馈", "confirmed": "已确认", "superseded": "已被失能请求替代",
}
class OperatorLog:
    def __init__(self, config):
        self.backend = config.backend
        self.credentials = secrets(config)
        self.turn = 0
        self.calls = {}
        self.tasks = {}

    def __call__(self, event):
        if isinstance(event, events.TranscriptDelta) and event.final:
            if event.role == "user":
                self.turn += 1
            role = {"user": "用户", "assistant": "助手"}.get(event.role)
            if role:
                text = public_text(event.text, self.credentials)
                line = "".join(c if c.isprintable() else " " for c in text)
                LOG.info("%s %s　%s", self.label, role, " ".join(line.split()))
        elif isinstance(event, events.ToolCallRequested):
            self.calls[event.call_id] = self.label, monotonic()
        elif isinstance(event, events.ToolCallFinished):
            label, started = self.calls.pop(event.call_id)
            result = event.result
            status = result.get("status", result.get("state"))
            if result.get("reason") == "busy":
                status = "busy"
            outcome = "参数或权限错误" if "error" in result else OUTCOMES.get(status, "返回结果")
            task = result.get("task_id")
            detail = f" #{task[:8]}" if task else ""
            LOG.info("%s %s %s%s %.2fs", label, NAMES.get(event.name, "未知操作"), outcome,
                     detail, monotonic() - started)
        elif isinstance(event, events.MotionStarting):
            self.tasks[event.task_id] = self.label, NAMES.get(event.motion, "动作")
        elif isinstance(event, (events.MotionCompleted, events.MotionCanceled, events.MotionFailed, events.MotionRejected)):
            label, motion = self.tasks.pop(event.task_id)
            outcome = {events.MotionCompleted: "完成", events.MotionCanceled: "已取消",
                       events.MotionFailed: "失败", events.MotionRejected: "已拒绝"}[type(event)]
            if isinstance(event, events.MotionFailed) and event.reason == "unconfirmed":
                outcome = "停稳未确认"
            LOG.info("%s %s #%s %s", label, motion, event.task_id[:8], outcome)
        elif isinstance(event, events.AssistantSpeechEnded) and self.backend == "qwen":
            LOG.info("%s Qwen %s", self.label, "已打断" if event.interrupted else "播放完成")
        elif isinstance(event, events.DriveStatus) and event.feedback_only:
            LOG.info("双臂当前反馈 左=%s 右=%s", event.left, event.right)
        elif isinstance(event, events.DriveStatus) and event.enable is not None:
            command = "使能双臂" if event.enable else "失能双臂"
            LOG.info("操作员 %s #%s %s 左=%s 右=%s", command, event.request_id[:8],
                     OUTCOMES[event.status], event.left, event.right)
        elif isinstance(event, events.ResponseError):
            LOG.warning("%s %s 回复异常", self.label, self.backend)
        elif isinstance(event, events.BackendStatus):
            LOG.info("%s %s", self.backend, "会话已连接" if event.connected else "会话已断开")

    @property
    def label(self):
        return f"第{self.turn}轮" if self.turn else "开场"
