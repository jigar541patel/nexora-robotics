"""Optional ESP32-CAM CameraWebServer /capture polling off the drive loop."""
import threading
import time
import urllib.request

import cv2
import numpy as np

from vision.crates import annotate


class Camera:
    def __init__(self, url):
        self.url = url
        self.done = threading.Event()
        self.latest = (0, None)
        threading.Thread(target=self.read, daemon=True).start()

    def read(self):
        while not self.done.is_set():
            try:
                with urllib.request.urlopen(self.url, timeout=.7) as response:
                    buf = response.read(512000)
                bgr = cv2.imdecode(np.frombuffer(buf,np.uint8), cv2.IMREAD_COLOR)
                if bgr is not None:
                    rgb, _ = annotate(bgr[:,:,::-1])
                    self.latest = time.monotonic(), rgb
            except (OSError, ValueError, cv2.error):
                pass
            self.done.wait(.12)

    def frame(self):
        stamp, image = self.latest
        return image if time.monotonic()-stamp < 1 else None

    def close(self):
        self.done.set()
