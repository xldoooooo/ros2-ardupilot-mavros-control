"""按检测器实际使用的 OpenCV 字典核验目标，支持离线只读检查旧表。"""

from functools import cache


@cache
def dictionary_ids() -> range:
    """OpenCV 行号即解码 ID。字典缺失时不提供目标，保留普通航线和旧表读取。"""
    try:
        import cv2
    except (ImportError, OSError):
        return range(0)
    try:
        aruco = cv2.aruco
        dictionary = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11)
        return range(len(dictionary.bytesList))
    except (AttributeError, TypeError, cv2.error):
        return range(0)


def target_error(tag_id: int) -> str:
    """只对本次所需目标报告阻断原因。"""
    ids = dictionary_ids()
    if not ids:
        return "OpenCV tag36h11 字典不可用，无法核验校准目标"
    if tag_id not in ids:
        return f"Tag {tag_id} 超出 tag36h11 字典范围 0～{ids[-1]}"
    return ""


def table_notice(tags) -> str:
    """完整旧表仍可读写，越界码仅作为提示。"""
    ids = dictionary_ids()
    if not ids:
        return "OpenCV tag36h11 字典不可用，当前没有可识别的目标"
    unsupported = sorted(tag_id for tag_id in tags if tag_id not in ids)
    return f"tag36h11 无法识别的 ID：{unsupported}" if unsupported else ""


def main(argv=None) -> int:
    """只读检查指定文件，按用户列出的目标决定是否可用。"""
    import argparse
    from pathlib import Path

    from .config import parse_tag_csv

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path, help="要检查的 tag_pose.csv")
    parser.add_argument("targets", type=int, nargs="*", help="本次需要的 Tag ID")
    args = parser.parse_args(argv)
    try:
        tags = parse_tag_csv(args.csv.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        print(f"读取失败：{exc}")
        return 1
    ids = dictionary_ids()
    if ids:
        print(f"tag36h11 范围 0～{ids[-1]}，表内共 {len(tags)} 个 Tag")
    if notice := table_notice(tags):
        print(notice)
    if not ids:
        return 1
    failed = False
    for tag_id in dict.fromkeys(args.targets):
        if error := target_error(tag_id):
            print(error)
            failed = True
        elif tag_id not in tags:
            print(f"表内缺少 Tag {tag_id}")
            failed = True
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
