"""Generate an offline SITL inspection page using records or selected batch attempts."""

import argparse
from pathlib import Path

from . import generate


def main():
    """Read and validate local evidence, then print the browser entry point."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("records", type=Path, nargs="+", help="隔离 SITL 记录或批次目录")
    parser.add_argument("--output", type=Path, required=True, help="新的验收页目录")
    parser.add_argument(
        "--verify-images", action="store_true", help="逐帧复核本机留存 JPEG 的摘要与解码，默认只复核抓拍"
    )
    args = parser.parse_args()
    try:
        print(generate(args.records, args.output, verify_images=args.verify_images))
    except (OSError, ValueError, KeyError, RuntimeError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
