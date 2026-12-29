"""摄像头采集、探测、抓拍与封装检查共用的 FFmpeg 参数规则。"""

from pathlib import Path

from .config import CameraConfig


# 录像始终复制原码流。容器映射同时用于 FFmpeg 单路输出和 tee 输出。
_MUXERS = {"mp4": "mp4", "mkv": "matroska", "avi": "avi"}
_MP4_FLAGS = "+frag_keyframe+empty_moov+default_base_moof"
# RFC 2435 的常规 RTP/JPEG 只携带标准 Huffman 表，质量 2 保持预览清晰度。
RTP_MJPEG_QUALITY = 2


def _frame_rate(fps: float) -> str:
    """保留命令行的有效数字规则，不能使用面板的三位小数格式。"""
    return str(int(fps)) if float(fps).is_integer() else f"{fps:g}"


def _device_input(config: CameraConfig, codec: str, rate: str) -> list[str]:
    """MJPEG 探测与正式采集必须请求相同的尺寸、帧率和设备。"""
    return [
        "-f", "v4l2", "-input_format", codec,
        "-video_size", f"{config.width}x{config.height}",
        "-framerate", rate, "-i", config.device,
    ]


def recording(
    ffmpeg: str, config: CameraConfig, partial: Path, *, normalize_mjpeg_for_rtsp: bool
) -> list[str]:
    """一次打开设备。仅在含 DRI 的 MJPEG 实时预览分支重编码。"""
    codec = "h264" if config.codec == "h264" else "mjpeg"
    rate = _frame_rate(config.fps)
    # FFmpeg 4.4 只有 setts 的 pts/dts 选项。两路沿用相同的输入 time-base。
    timestamps = f"setts=pts=N/({rate}*TB):dts=N/({rate}*TB)"
    capture = [
        ffmpeg, "-hide_banner", "-loglevel", "warning", "-nostats",
        "-thread_queue_size", "512", *_device_input(config, codec, rate),
    ]
    copy = ["-map", "0:v:0", "-an", "-c:v", "copy", "-bsf:v", timestamps]
    progress = ["-progress", "pipe:1"]
    if normalize_mjpeg_for_rtsp:
        # FFmpeg 6/7 的 RTP/JPEG 发送端丢失 restart interval。录像不受此限制。
        muxer = ["-f", _MUXERS[config.container]]
        if config.container == "mp4":
            muxer.extend(["-movflags", _MP4_FLAGS])
        return [
            *capture, *progress, *copy, *muxer, str(partial),
            "-map", "0:v:0", "-an", "-c:v", "mjpeg", "-pix_fmt", "yuvj420p",
            "-q:v", str(RTP_MJPEG_QUALITY), "-huffman", "default", "-bsf:v", timestamps,
            "-f", "rtsp", "-rtsp_transport", "tcp", config.local_rtsp_url,
        ]
    stream = f"[f=rtsp:rtsp_transport=tcp:onfail=abort]{config.local_rtsp_url}"
    options = f"f={_MUXERS.get(config.container, 'avi')}"
    if config.container == "mp4":
        options += f":movflags={_MP4_FLAGS}"
    recording_output = f"[{options}:onfail=abort]{partial}"
    return [*capture, *copy, *progress, "-f", "tee", f"{stream}|{recording_output}"]


def jpeg_probe(ffmpeg: str, config: CameraConfig) -> list[str]:
    """只读取一帧原始压缩数据，供 JPEG 头部兼容性检查。"""
    return [
        ffmpeg, "-nostdin", "-hide_banner", "-loglevel", "error",
        *_device_input(config, "mjpeg", _frame_rate(config.fps)),
        "-map", "0:v:0", "-frames:v", "1", "-c:v", "copy", "-f", "image2pipe", "pipe:1",
    ]


def snapshot(ffmpeg: str, config: CameraConfig, destination: Path) -> list[str]:
    """低探测延迟，仅解码 RTSP 的首个关键帧。"""
    return [
        ffmpeg, "-hide_banner", "-loglevel", "error", "-rtsp_transport", "tcp",
        "-analyzeduration", "0", "-probesize", "32768", "-fflags", "nobuffer",
        "-skip_frame", "nokey", "-i", config.local_rtsp_url,
        "-map", "0:v:0", "-frames:v", "1", "-vsync", "passthrough",
        "-q:v", "2", "-y", str(destination),
    ]


def stream_probe(ffprobe: str, config: CameraConfig) -> list[str]:
    """请求本机 RTSP 的第一路视频流描述，供启动检查。"""
    return [
        ffprobe, "-v", "error", "-rtsp_transport", "tcp", "-select_streams", "v:0",
        "-show_entries", "stream=codec_name,width,height", "-of", "json", config.local_rtsp_url,
    ]


def verify_recording(ffmpeg: str, container: str, partial: Path) -> list[str]:
    """限定容器并解码首帧，避免把空 moov 或单张图片当作录像。完整解码由地面负责。"""
    demuxer = "mov" if container == "mp4" else _MUXERS[container]
    return [
        ffmpeg, "-v", "error", "-nostdin", "-xerror", "-abort_on", "empty_output",
        "-f", demuxer, "-i", str(partial), "-map", "0:V:0", "-frames:v", "1", "-f", "null", "-",
    ]
