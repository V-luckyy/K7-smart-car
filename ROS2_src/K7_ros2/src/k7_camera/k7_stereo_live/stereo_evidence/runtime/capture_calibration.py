import cv2


def split_physical_eyes(frame, actual_w, left_half="right"):
    if frame.ndim < 2 or actual_w != frame.shape[1] or actual_w % 2:
        raise ValueError('双目原始帧宽度必须为偶数且与实际宽度一致')
    first = frame[:, :actual_w // 2]
    second = frame[:, actual_w // 2:]
    if left_half == 'left':
        return first, second
    return second, first

def configure_exposure(cap, exposure):
    # V4L2 菜单值：3 自动曝光时间，1 手动。set 返回成功仍须读回核对。
    def apply(prop, value, name):
        ok = cap.set(prop, value)
        actual = cap.get(prop)
        if not ok or actual != value:
            raise RuntimeError(
                f"{name}设置失败：请求 {value}，读回 {actual}，set={ok}"
            )

    apply(cv2.CAP_PROP_AUTO_EXPOSURE, 3 if exposure is None else 1, "曝光模式")
    if exposure is not None:
        apply(cv2.CAP_PROP_EXPOSURE, exposure, "手动曝光值")

def open_stereo_capture(device, eye_size, fps, pixel_format, *, latest_only=False):
    width, height = eye_size
    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise RuntimeError(f'无法打开 /dev/video{device}，请检查摄像头连接')

    fourcc = cv2.VideoWriter_fourcc(*pixel_format)
    cap.set(cv2.CAP_PROP_FOURCC, fourcc)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 2 * width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)
    try:
        buffer_ok = latest_only and cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    except cv2.error:
        buffer_ok = False

    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    actual_fourcc = int(cap.get(cv2.CAP_PROP_FOURCC))
    actual_format = ''.join(
        chr((actual_fourcc >> shift) & 255) for shift in range(0, 32, 8)
    )
    if (actual_w, actual_h, actual_format) != (2 * width, height, pixel_format):
        cap.release()
        raise RuntimeError(
            f'相机模式不匹配：实际 {actual_w}x{actual_h} {actual_format!r}，'
            f'要求 {2 * width}x{height} {pixel_format}'
        )

    actual_fps = cap.get(cv2.CAP_PROP_FPS)
    print(
        f'/dev/video{device} {actual_w}x{actual_h} {actual_format}, '
        f'请求 {fps:g} fps，驱动报告 {actual_fps:g} fps；'
        f'单帧缓冲设置：{buffer_ok}', flush=True
    )
    return cap
