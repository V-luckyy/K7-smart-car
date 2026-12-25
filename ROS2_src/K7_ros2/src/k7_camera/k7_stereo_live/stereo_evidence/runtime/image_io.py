"""Unicode-safe image IO shared by the K7 command line tools."""
import cv2
import numpy as np


def read_image(path, flags=cv2.IMREAD_COLOR):
    result = cv2.imdecode(np.fromfile(path, dtype=np.uint8), flags)
    if result is None:
        raise ValueError(f'Cannot decode {path}')
    return result


def write_image(path, image):
    ok, output = cv2.imencode(path.suffix, image)
    if not ok:
        raise OSError(f'Cannot encode {path}')
    output.tofile(path)
