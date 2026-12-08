"""Offscreen recording; encoding speed never changes simulation timing."""
import math
import numpy as np


class PushVideo:
    def __init__(self, env, path, dt, speed=3.):
        import cv2
        if not math.isfinite(speed) or speed <= 0:
            raise ValueError('Video speed must be positive and finite')
        self.cv2, self.env = cv2, env
        self.fps = speed / dt
        self.writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*'mp4v'),
                                      self.fps, (1280, 800))
        if not self.writer.isOpened():
            raise RuntimeError(f'Cannot open video output: {path}')
        self.frames = 0

    def capture(self, task):
        self.env.simulator.sync(force_sync=True)
        renderer = self.env.simulator.renderer
        renderer.set_camera([0., -6., 8.], [0., 0., 0.], [0., 0., 1.], cache=False)
        rgb = np.asarray(renderer.render(modes=('rgb',))[0])[..., :3]
        if np.issubdtype(rgb.dtype, np.floating):
            rgb = np.clip(rgb, 0, 1)*255
        frame = self.cv2.cvtColor(np.asarray(rgb, dtype=np.uint8), self.cv2.COLOR_RGB2BGR)
        frame = self.cv2.resize(frame, (1280, 800))
        self.cv2.putText(frame, f'{task.state} | simulation {task.elapsed:.1f}s | {task.reason}',
                         (24, 40), self.cv2.FONT_HERSHEY_SIMPLEX, .8, (255, 255, 255), 2)
        self.writer.write(frame)
        self.frames += 1

    def close(self):
        self.writer.release()
