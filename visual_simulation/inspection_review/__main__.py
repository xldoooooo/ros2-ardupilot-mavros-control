"""Generate an offline SITL inspection page using records or selected batch attempts."""

import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

from ..inspection_media.originals import add_source_options, source_proof
from ..inspection_media.volume_io import local_proof
from ..recording import write_json
from ..review_inputs import record_path, shared_record
from . import generate


def _combined(record, args):
    """Publish the page and optional derivatives only after all source guards pass."""
    output = args.output.expanduser().absolute()
    if output.exists() or output.is_symlink():
        raise FileExistsError(f"联合核验请选择新目录 · {output}")
    output.parent.mkdir(parents=True, exist_ok=True)
    # Keep the same directory depth so links to source media survive the rename.
    with TemporaryDirectory(dir=output.parent) as staging:
        folder = Path(staging)
        with shared_record(record, metrics=False):
            proof = local_proof(record, json.loads((record / "manifest.json").read_bytes()),
                                source_proof(record, args))
            if args.verify_media:
                from ..inspection_media.__main__ import verify

                media = verify(record, args.verify_media, originals=proof)
            generate([record], folder, verify_images=args.verify_images, originals=proof)
            if args.verify_media:
                write_json(folder / "inspection_media.json", [media])
            if args.with_replay:
                from ..ue.record import export

                export(record, folder / "replay", originals=proof)
        folder.rename(output)
    return output / "index.html"


def main():
    """Read and validate local evidence, then print the browser entry point."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("records", type=Path, nargs="+", help="隔离 SITL 记录或批次目录")
    parser.add_argument("--output", type=Path, required=True, help="新的验收页目录")
    add_source_options(parser)
    parser.add_argument("--with-replay", action="store_true", help="单航次复用同一次核验，在验收页目录中导出 replay/")
    parser.add_argument("--verify-media", choices=("08", "0D"), help="按指定终态核验媒体，复用解码与 PTS 证据")
    parser.add_argument(
        "--verify-images", action="store_true", help="逐帧复核本机留存 JPEG 的摘要与解码，默认只复核抓拍"
    )
    args = parser.parse_args()
    try:
        if args.original_report or args.with_replay or args.verify_media:
            if len(args.records) != 1 or (args.records[0] / "batch.json").exists():
                parser.error("异地验卷与联合导出只接受单个航次")
            print(_combined(record_path(args.records[0]).absolute(), args))
        else:
            print(generate(args.records, args.output, verify_images=args.verify_images, originals=args.original_volumes))
    except (OSError, ValueError, KeyError, RuntimeError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
