"""Select a ground video backend, report degradation and fall back to software processing."""

import argparse
from collections import deque
from fractions import Fraction
import json
import logging
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile
import time

# The supervisor and CPU worker also launch this file directly.
_PROJECT_ROOT = Path(__file__).resolve().parents[1]
if not __package__:
    if str(_PROJECT_ROOT) in sys.path:
        sys.path.remove(str(_PROJECT_ROOT))
    sys.path.insert(0, str(_PROJECT_ROOT))

from video_service.camera_app.relay_status import status_path, write_status
from video_service.relay_calibration import Calibration, DEFAULT_INTRINSICS
from video_service.relay_config import render_devices

# Retain the Intel fast path, then probe NVIDIA and AMD before software fallback.
GPU_BACKENDS = ('intel', 'nvidia', 'amd')
# Finite probes never touch the user's output; slow driver initialization gets a generous timeout.
PROBE_TIMEOUT = 40
# Allow a blocked 15 s RTSP read to return before the encoder drains and closes its file.
WORKER_STOP_SECONDS = 20
# Bound reaping separately after SIGKILL, even if a driver is unresponsive.
WORKER_REAP_SECONDS = 2
# A stable per-user installation keeps optional Intel drivers out of experiment directories.
DEFAULT_INTEL_RUNTIME = Path(os.environ.get('XDG_DATA_HOME', Path.home() / '.local/share')) / 'ros2-ardupilot-video/intel-opencl'
# SDP describes RTSP video tracks; limit the analysis window without changing network timeouts.
RTSP_PROBE_OPTIONS = ['-analyzeduration', '200000', '-probesize', '5000000', '-fpsprobesize', '8']


def bitrate_value(value):
    """Accept FFmpeg-style integer bitrates with an optional k/M suffix."""
    match = re.fullmatch(r'(\d+(?:\.\d+)?)([kKmM]?)', value)
    if not match:
        raise argparse.ArgumentTypeError('Use a positive bitrate such as 8M or 8000000')
    result = int(float(match[1]) * {'': 1, 'k': 1000, 'm': 1000000}[match[2].lower()])
    if result <= 0:
        raise argparse.ArgumentTypeError('Bitrate must be positive')
    return result


def frame_step(args):
    """Return an exact integer sampling ratio without rounding a requested 30 fps down to 25."""
    source, target = getattr(args, 'source_fps', None), getattr(args, 'fps', None)
    # A gap or variable cadence can make even an integer average ratio misleading.
    if not source or not target or getattr(args, 'rate_mismatch', False):
        return None
    ratio = Fraction(str(source)) / Fraction(str(target))
    return int(ratio) if ratio.denominator == 1 and ratio >= 1 else None


def build_command(args, backend, shader_path, input_url=None, output_url=None, probe=False):
    """Build one FFmpeg GPU pipeline, preserving source frame timing."""
    source, destination = input_url or args.input, output_url or args.output
    command = [args.ffmpeg, '-hide_banner', '-nostdin', '-loglevel', 'warning']
    if backend == 'intel':
        device = getattr(args, 'intel_device', None) or args.device
        command += ['-init_hw_device', f'vaapi=va:{device}', '-init_hw_device', 'opencl=ocl@va',
                    '-filter_hw_device', 'ocl', '-hwaccel', 'vaapi', '-hwaccel_device', 'va',
                    '-hwaccel_output_format', 'vaapi']
        filters = ('hwmap=derive_device=opencl:mode=read+direct,'
                   f'program_opencl=source={shader_path}:kernel=rectify,'
                   'hwmap=derive_device=vaapi:reverse=1:mode=write+direct,format=vaapi')
        encoder = ['-c:v', 'h264_vaapi']
    elif backend == 'amd':
        device = getattr(args, 'amd_device', None) or args.device
        command += ['-init_hw_device', f'vaapi=va:{device}', '-init_hw_device', 'vulkan=vk@va',
                    '-filter_hw_device', 'vk', '-hwaccel', 'vaapi', '-hwaccel_device', 'va',
                    '-hwaccel_output_format', 'vaapi']
        # AMD encoder surfaces are not Vulkan-renderable; transfer a Vulkan-owned output through RAM.
        filters = ('hwmap=derive_device=vulkan,'
                   f'libplacebo=custom_shader_path={shader_path}:format=yuv420p,'
                   'hwdownload,format=yuv420p,'
                   f'scale=in_range={args.color_range}:out_range={args.color_range},format=nv12,'
                   'hwupload=derive_device=vaapi')
        encoder = ['-c:v', 'h264_vaapi']
    else:
        command += ['-init_hw_device', f'opencl=ocl:{args.opencl_device}', '-filter_hw_device', 'ocl',
                    '-hwaccel', 'cuda', '-hwaccel_device', str(args.cuda_device),
                    '-hwaccel_output_format', 'cuda']
        # NVIDIA does not share VAAPI surfaces: explicit host transfers bridge CUDA and OpenCL.
        filters = (f'hwdownload,format=nv12,scale=in_range={args.color_range}:out_range={args.color_range},format=yuv420p,hwupload,'
                   f'program_opencl=source={shader_path}:kernel=rectify,'
                   'hwdownload,format=yuv420p')
        encoder = ['-c:v', 'h264_nvenc', '-gpu', str(args.cuda_device), '-preset', 'p4', '-tune', 'll']
    if source.startswith('rtsp://'):
        command += ['-rtsp_transport', 'tcp', '-timeout', '15000000', *RTSP_PROBE_OPTIONS]
    fps = getattr(args, 'fps', None)
    step = frame_step(args)
    if fps:
        if step is not None:
            # Unlike select, framestep updates the encoder's rate-control clock as well as dropping frames.
            filters += f',framestep={step}'
        else:
            # Keep products integral until division: 70*60*TB can round above 7 at 600 Hz.
            tick = getattr(args, 'source_time_base', None) if source == args.input else None
            scale = Fraction(str(fps)) * (tick or 1)
            divisor = str(scale.denominator)
            if not tick:
                # The probe fixture may have its own clock. Recover reciprocal integer clocks exactly.
                clock = 'if(eq(TB,1/round(1/TB)),round(1/TB),1/TB)'
                divisor = f'({divisor}*{clock})'

            def slot(pts):
                if tick and args.integral_frame_ticks:
                    return f'floor(({pts}-start_pts)*{scale.numerator}/{divisor})'
                return f'ceil(({pts}-start_pts+1)*{scale.numerator}/{divisor})'

            filters += f",select='isnan(prev_selected_pts)+gt({slot('pts')},{slot('prev_selected_pts')})'"
    command += ['-threads', '2', '-i', source, '-map', '0:v:0', '-an', '-vf', filters,
                *encoder, '-b:v', args.bitrate, '-g', str(args.gop), '-bf', '0']
    if fps:
        command += ['-enc_time_base', '1/90000']
        if step is None:
            # The noninteger fallback preserves timing; its rate-control limitation is warned at startup.
            command += ['-bsf:v', f'h264_metadata=tick_rate={2 * fps}']
    command += ['-fps_mode', 'passthrough', '-chroma_sample_location', args.chroma_location]
    if args.color_range != 'auto':
        command += ['-color_range', args.color_range]
    if probe:
        return command + ['-frames:v', '2', '-f', 'null', '-']
    if args.duration:
        command += ['-t', str(args.duration)]
    if args.frames:
        command += ['-frames:v', str(args.frames)]
    command += ['-progress', str(args.progress), '-stats_period', '1']
    if getattr(args, 'recording', None):
        # The supervisor supplies a simple symlink so tee never parses user path characters.
        recording = args.recording_output
        return command + ['-flags', '+global_header', '-f', 'tee', '-n',
                          f'[f=matroska]{recording}|[f=rtsp:rtsp_transport=tcp]{destination}']
    if destination.startswith('rtsp://'):
        command += ['-f', 'rtsp', '-rtsp_transport', 'tcp']
    return command + ['-n', destination]


def run_probe(command, env=None):
    """Return a concise failure reason after an actual bounded hardware operation."""
    try:
        result = subprocess.run(command, capture_output=True, text=True, timeout=PROBE_TIMEOUT, env=env)
        if result.returncode:
            return '\n'.join(result.stderr.strip().splitlines()[-6:]) or f'Exit {result.returncode}'
    except (OSError, subprocess.TimeoutExpired) as exc:
        return str(exc)
    return ''


def intel_environment(runtime, temporary):
    """Discover an extracted Intel runtime and configure only its FFmpeg subprocesses."""
    libraries = list(runtime.expanduser().glob('usr/lib/*/intel-opencl/libigdrcl.so'))
    if not libraries:
        return None
    library = libraries[0].resolve()
    icd = temporary / 'intel-icd'
    icd.mkdir(exist_ok=True)
    (icd / 'intel.icd').write_text(str(library) + '\n')
    environment = os.environ.copy()
    environment['OCL_ICD_VENDORS'] = str(icd)
    paths = [str(library.parent.parent), str(library.parent)]
    if environment.get('LD_LIBRARY_PATH'):
        paths.append(environment['LD_LIBRARY_PATH'])
    environment['LD_LIBRARY_PATH'] = ':'.join(paths)
    return environment


def validate_source(args, calibration):
    """Check real input geometry before choosing an output backend."""
    command = [args.ffprobe, '-v', 'error']
    if args.input.startswith('rtsp://'):
        command += ['-rtsp_transport', 'tcp', '-timeout', '15000000', *RTSP_PROBE_OPTIONS]
    command += ['-select_streams', 'v:0', '-show_entries',
                'stream=width,height,color_range,avg_frame_rate,r_frame_rate,time_base', '-of', 'json', args.input]
    result = subprocess.run(command, capture_output=True, text=True, timeout=PROBE_TIMEOUT)
    if result.returncode:
        raise RuntimeError(f'无法读取输入视频：{result.stderr.strip()}')
    streams = json.loads(result.stdout).get('streams', [])
    if not streams:
        raise RuntimeError('输入没有视频轨道')
    args.color_range = streams[0].get('color_range', 'auto')

    def positive_fraction(name):
        try:
            value = Fraction(streams[0].get(name, '0/1'))
        except (ValueError, ZeroDivisionError, TypeError):
            return None
        return value if value > 0 else None

    average = positive_fraction('avg_frame_rate')
    grid = positive_fraction('r_frame_rate')
    tick = positive_fraction('time_base')
    args.source_fps = average or grid
    args.rate_mismatch = bool(average and grid and average != grid)
    args.source_time_base = tick
    args.integral_frame_ticks = bool(tick and grid and (tick * grid).numerator == 1)
    if getattr(args, 'fps', None) and frame_step(args) is None:
        logging.warning('输入平均帧率 %s、标称帧率 %s、目标 %s；GPU 使用时间戳抽帧，实际帧率及码率可能偏离目标',
                        average or '未知', grid or '未知', args.fps)
    actual = streams[0]['width'], streams[0]['height']
    if actual != (calibration.width, calibration.height):
        raise ValueError(f'输入尺寸 {actual} 与标定 {calibration.width}×{calibration.height} 不符，请选择对应标定')


def cpu_command(args):
    """Start software processing separately so signal and error handling remain uniform."""
    command = [sys.executable, str(Path(__file__).resolve()), '--worker-cpu',
               '--input', args.input, '--output', args.output, '--intrinsics', str(args.intrinsics),
               '--chroma-location', args.chroma_location, '--bitrate', args.bitrate,
               '--gop', str(args.gop), '--cpu-threads', str(args.cpu_threads), '--progress', str(args.progress)]
    if args.duration:
        command += ['--duration', str(args.duration)]
    if args.frames:
        command += ['--frames', str(args.frames)]
    if getattr(args, 'fps', None):
        command += ['--fps', str(args.fps)]
    if getattr(args, 'recording', None):
        command += ['--recording', str(args.recording)]
    return command


def supervise(args, calibration, state):
    """Probe GPUs, preserving recording fragments if a live backend fails."""
    stopping = False
    probing = True

    def stop(signum, frame):
        """Interrupt startup probes, but never interrupt Popen or re-enter its wait lock."""
        nonlocal stopping
        stopping = True
        if probing:
            raise KeyboardInterrupt

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)

    def report(stage, backend='', warning='', detail=''):
        """Publish state for terminal users and the independent camera panel."""
        state.update(state=stage, backend=backend, warning=warning, detail=detail)
        try:
            write_status(status_path(args.output), state)
        except OSError as exc:
            logging.warning('无法写入面板状态：%s', exc)

    with tempfile.TemporaryDirectory(prefix='ground-relay-') as temporary:
        root = Path(temporary)
        # Generated paths contain no filtergraph metacharacters, unlike arbitrary calibration paths.
        shader = root / 'rectify.cl'
        shader.write_text(calibration.shader())
        vulkan_shader = root / 'rectify.hook'
        vulkan_shader.write_text(calibration.shader(vulkan=True))
        shaders = {candidate: vulkan_shader if candidate == 'amd' else shader for candidate in GPU_BACKENDS}
        if args.progress is None:
            args.progress = root / 'progress.txt'
        backend, failures, worker_environment = 'cpu', [], None
        candidates = GPU_BACKENDS if args.backend == 'auto' else (() if args.backend == 'cpu' else (args.backend,))
        if candidates:
            report('starting')
            fixture = root / 'probe.mp4'
            reason = run_probe([args.ffmpeg, '-hide_banner', '-loglevel', 'error', '-f', 'lavfi', '-i',
                                f'color=size={calibration.width}x{calibration.height}:rate={getattr(args, "source_fps", None) or 30}',
                                '-frames:v', '2', '-c:v', 'libx264', '-threads', '2', '-y', str(fixture)])
            if reason:
                failures.append(f'GPU探测样本生成失败：{reason}')
            else:
                for candidate in candidates:
                    if stopping:
                        break
                    requested = getattr(args, f'{candidate}_device', None) or args.device
                    devices = render_devices(candidate, requested) if candidate in ('intel', 'amd') else [None]
                    for device in devices:
                        if device is not None:
                            setattr(args, f'{candidate}_device', device)
                        command = build_command(args, candidate, shaders[candidate], str(fixture), probe=True)
                        reason = run_probe(command)
                        candidate_environment = None
                        if reason and candidate == 'intel':
                            candidate_environment = intel_environment(args.intel_opencl_runtime, root)
                            if candidate_environment is not None:
                                reason = run_probe(command, env=candidate_environment)
                                if not reason:
                                    logging.info('已自动加载用户级 Intel OpenCL 运行时：%s', args.intel_opencl_runtime)
                        if not reason:
                            backend, worker_environment = candidate, candidate_environment
                            break
                        failures.append(f'{candidate} ({device or args.cuda_device}): {reason}')
                    if backend != 'cpu':
                        if device is not None:
                            logging.info('已选择 %s render 设备：%s', candidate, device)
                        break
        warning = ''
        if backend == 'cpu':
            warning = ('GPU 后端不可用，已回退 CPU 兼容模式；处理速度可能下降。' if candidates else
                       '已选择 CPU 兼容模式；处理速度可能下降。')
            logging.warning('%s\n%s', warning, '\n'.join(failures))
        elif backend == 'nvidia':
            logging.info('使用 NVIDIA：NVDEC → OpenCL 去畸变 → NVENC（含主存搬运）')
        elif backend == 'amd':
            logging.info('使用 AMD：VAAPI → Vulkan/libplacebo 去畸变 → VAAPI（含主存搬运）')
        else:
            logging.info('使用 Intel：VAAPI → OpenCL → VAAPI 共享表面')
        probing = False
        while not stopping:
            report('starting', backend, warning, '\n'.join(failures))
            args.progress.unlink(missing_ok=True)
            if backend != 'cpu' and getattr(args, 'recording', None):
                # Reserve exclusively; tee writes only this new file, never an existing recording.
                with args.recording.open('xb'):
                    pass
                args.recording_output = root / 'recording.mkv'
                args.recording_output.symlink_to(args.recording.resolve())
            command = cpu_command(args) if backend == 'cpu' else build_command(args, backend, shaders[backend])
            error_log = root / 'worker.log'
            with error_log.open('w') as errors:
                process = subprocess.Popen(command, stdout=subprocess.DEVNULL, stderr=errors,
                                           env=worker_environment if backend == 'intel' else None)
                marked_running = False
                try:
                    while not stopping and process.poll() is None:
                        if not marked_running:
                            try:
                                progress = args.progress.read_text(errors='replace')
                            except OSError:
                                progress = ''
                            if re.search(r'frame=\s*[1-9]\d*', progress):
                                report('running', backend, warning, '\n'.join(failures))
                                marked_running = True
                        time.sleep(0.2)
                finally:
                    # A monitor exception must not orphan a publisher or an unfinished recorder.
                    if process.poll() is None:
                        process.send_signal(signal.SIGINT)
                        try:
                            process.wait(timeout=WORKER_STOP_SECONDS)
                        except subprocess.TimeoutExpired:
                            process.kill()
                            process.wait(timeout=WORKER_REAP_SECONDS)
            code = process.returncode
            with error_log.open() as errors:
                detail = ''.join(deque(errors, maxlen=12)).strip()
            # FFmpeg reports 255 after graceful SIGINT. A killed or failed encoder
            # must still leave an interruption on its recording.
            if stopping and (code == 0 or (backend != 'cpu' and code == 255)):
                report('stopped', backend, warning)
                return 0
            if code == 0:
                try:
                    progress = args.progress.read_text(errors='replace')
                except OSError:
                    progress = ''
                if re.search(r'frame=\s*[1-9]\d*', progress):
                    report('completed', backend, warning)
                    return 0
                code, detail = 1, '处理进程没有报告任何已输出的视频帧'
            logging.error('%s 处理退出（%s）：%s', backend, code, detail)
            detail = f'{backend} 退出码 {code}：{detail}'
            failures.append(detail)
            if stopping or backend == 'cpu' or getattr(args, 'recording', None):
                # The owner starts a new recording fragment when recovering a live GPU failure.
                report('error', backend, warning, detail)
                return 1
            # Preserve an interrupted local output before replaying the source from its beginning.
            if not args.output.startswith('rtsp://') and Path(args.output).exists():
                output = Path(args.output)
                saved = output.with_name(f'{output.stem}.gpu-failed-{time.time_ns()}{output.suffix}')
                output.rename(saved)
                logging.warning('GPU 失败输出已保留：%s', saved)
            backend = 'cpu'
            warning = 'GPU 处理已中断，正在切换 CPU 兼容模式；流存在中断，录像不能据此保证完整。'
            logging.warning(warning)
        report('stopped', backend, warning)
    return 0


def main():
    """Validate inputs and expose a standalone, observable compatibility relay."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--recording', type=Path, help='Save the same encoded RTSP packets to a new Matroska file')
    parser.add_argument('--backend', choices=('auto', *GPU_BACKENDS, 'cpu'), default='auto')
    parser.add_argument('--intrinsics', type=Path, default=DEFAULT_INTRINSICS)
    parser.add_argument('--device', default='auto', help='Render device or auto (discover and probe available devices)')
    parser.add_argument('--intel-device', help='Intel render device; overrides --device for Intel only')
    parser.add_argument('--amd-device', help='AMD render device; overrides --device for AMD only')
    parser.add_argument('--intel-opencl-runtime', type=Path, default=DEFAULT_INTEL_RUNTIME,
                        help='Extracted Intel runtime used if the normal environment fails')
    parser.add_argument('--cuda-device', type=int, default=0)
    parser.add_argument('--opencl-device', default=',device_type=gpu,platform_vendor=NVIDIA')
    parser.add_argument('--chroma-location', choices=('left', 'center'), default='left')
    parser.add_argument('--bitrate', default='8M')
    parser.add_argument('--fps', type=float, help='Limit output frame rate without filling source timestamp gaps')
    parser.add_argument('--gop', type=int, default=60)
    parser.add_argument('--cpu-threads', type=int, default=4)
    parser.add_argument('--ffmpeg', default='ffmpeg')
    parser.add_argument('--ffprobe', default='ffprobe')
    parser.add_argument('--duration', type=float)
    parser.add_argument('--frames', type=int)
    parser.add_argument('--progress', type=Path)
    parser.add_argument('--worker-cpu', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()

    def interrupt_startup(signum, frame):
        """Let subprocess.run reap a probe when startup is interrupted."""
        raise KeyboardInterrupt

    if not args.worker_cpu:
        signal.signal(signal.SIGTERM, interrupt_startup)
    logging.basicConfig(level=logging.INFO, format='[ground-relay] %(levelname)s %(message)s')
    state = dict(pid=os.getpid(), output=args.output, backend='', state='starting', warning='', detail='')
    try:
        args.bitrate_value = bitrate_value(args.bitrate)
        if args.fps is not None and (not math.isfinite(args.fps) or args.fps <= 0):
            raise ValueError('FPS must be positive and finite')
        if args.cpu_threads <= 0 or args.gop <= 0 or (args.frames is not None and args.frames <= 0) or (args.duration is not None and args.duration <= 0):
            raise ValueError('Threads, GOP, frames and duration must be positive')
        if args.recording:
            if not args.output.startswith('rtsp://'):
                raise ValueError('--recording requires an RTSP output')
            if args.recording.exists() or args.recording.is_symlink():
                raise FileExistsError(f'录像已存在，避免覆盖：{args.recording}')
            args.recording.parent.mkdir(parents=True, exist_ok=True)
        calibration = Calibration(args.intrinsics, args.chroma_location)
        if args.worker_cpu:
            from video_service.relay_cpu import run_cpu
            run_cpu(args, calibration)
            return 0
        if not args.output.startswith('rtsp://') and Path(args.output).exists():
            raise FileExistsError(f'输出已存在，避免覆盖：{args.output}')
        try:
            write_status(status_path(args.output), state)
        except OSError as exc:
            logging.warning('无法写入面板状态：%s', exc)
        validate_source(args, calibration)
        return supervise(args, calibration, state)
    except (Exception, KeyboardInterrupt) as exc:
        interrupted = isinstance(exc, KeyboardInterrupt)
        if interrupted:
            logging.info('中继已停止')
        else:
            logging.error('%s', exc)
        if not args.worker_cpu:
            state.update(state='stopped' if interrupted else 'error', detail=str(exc))
            try:
                write_status(status_path(args.output), state)
            except OSError:
                pass
        return 0 if interrupted else 1


if __name__ == '__main__':
    sys.exit(main())
