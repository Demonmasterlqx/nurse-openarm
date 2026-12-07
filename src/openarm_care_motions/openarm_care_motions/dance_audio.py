"""Clock a prepared WAV against the two JTC header stamps."""

import gi
from openarm_mit_bringup.motion_clients import common_start

gi.require_version("Gst", "1.0")
from gi.repository import Gst  # noqa: E402


class ScorePlayer:
    def __init__(self, path, device, headless, ros_clock, markers, log):
        Gst.init(None)
        self.log = log
        self.ros_clock = ros_clock
        self.markers = iter([(0.0, "start"), *markers])
        self.next_marker = next(self.markers)
        sink = "fakesink sync=true signal-handoffs=true" if headless else "alsasink"
        self.pipe = Gst.parse_launch(
            "filesrc name=file ! wavparse ! audioconvert ! audioresample ! " + sink + " name=out"
        )
        self.pipe.get_by_name("file").set_property("location", str(path))
        output = self.pipe.get_by_name("out")
        if headless:
            output.connect("handoff", self.handoff)
        else:
            output.set_property("device", device)
        self.clock = Gst.SystemClock.obtain()
        self.pipe.use_clock(self.clock)
        self.pipe.set_start_time(Gst.CLOCK_TIME_NONE)
        self.bus = self.pipe.get_bus()
        self.done = False
        self.started = False

    def start(self):
        self.pipe.set_state(Gst.State.PAUSED)
        state, _, _ = self.pipe.get_state(400 * Gst.MSECOND)
        self.poll()
        if state != Gst.StateChangeReturn.SUCCESS:
            raise RuntimeError("audio device did not preroll before the downbeat")
        start = common_start(self.ros_clock)
        lead = start.nanoseconds - self.ros_clock.now().nanoseconds
        if lead < 100_000_000:
            raise RuntimeError("audio missed the scheduled start")
        self.pipe.set_base_time(self.clock.get_time() + lead)
        if self.pipe.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
            self.poll()
            raise RuntimeError("audio pipeline failed to start")
        self.started = True
        self.log("scheduled", start_ns=start.nanoseconds)
        return start

    def handoff(self, sink, buf, pad):
        # Timestamp the sink's delivery of the buffer containing each score accent.
        received = self.ros_clock.now().nanoseconds
        while self.next_marker and self.next_marker[0] * Gst.SECOND < buf.pts + buf.duration:
            at, label = self.next_marker
            self.log("pcm", label=label, score_s=at, pts_ns=buf.pts, sink_ns=received)
            self.next_marker = next(self.markers, None)

    def poll(self):
        msg = self.bus.pop_filtered(Gst.MessageType.ERROR | Gst.MessageType.EOS)
        if msg is not None:
            if msg.type == Gst.MessageType.ERROR:
                raise RuntimeError(msg.parse_error()[0].message)
            self.done = True
            self.log("audio_eos")

    def close(self):
        before = (
            self.pipe.get_by_name("out").get_property("stats").get_value("rendered")
            if self.started
            else 0
        )
        self.pipe.set_state(Gst.State.NULL)
        if self.started:
            self.log("audio_closed", eos=self.done, rendered_buffers=before)
            self.started = False
