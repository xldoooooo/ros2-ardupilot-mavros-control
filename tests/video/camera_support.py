"""Device-free FFmpeg launch for capture and archive integration tests."""

import subprocess
from threading import Thread
from unittest.mock import Mock, patch


class SyntheticEncoder:
    """Keep the real launch and monitor logic while replacing only the child and thread start."""

    def start(self, camera, partial, stdout=None):
        self.child = Mock(stdout=stdout)
        self.child.wait.return_value = self.child.poll.return_value = 1
        with (patch.object(subprocess, 'Popen', return_value=self.child),
              patch.object(Thread, 'start', autospec=True) as start):
            type(camera)._start_ffmpeg(camera, camera.config, partial)
        self.monitor, = start.call_args.args
