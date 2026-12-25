import cv2
import numpy as np


def _paint(values, valid, gain, offset):
    # OpenCV converts and saturates in one pass. The validity mask always wins.
    idx = cv2.addWeighted(values, gain, values, 0., offset, dtype=cv2.CV_8U)
    color = cv2.applyColorMap(idx, cv2.COLORMAP_TURBO)
    return cv2.bitwise_and(color, color, mask=valid.view(np.uint8))
