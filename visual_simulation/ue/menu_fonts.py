"""Rebuild or audit the two Bay Sans SC subsets used by StrawberrySim's Slate UI."""

import argparse
import hashlib
import re
import tempfile
from io import BytesIO
from pathlib import Path
from urllib.request import urlopen

from fontTools import subset
from fontTools.ttLib import TTFont

PROJECT = Path(__file__).resolve().parent / "StrawberrySim"
SOURCE = PROJECT / "Plugins/Strawberry/Source"
OUTPUT = PROJECT / "Content/Explore"
# These labels arrive over the station's display stream, outside C++ literals.
TWIN_HAN = (
    "数字孪生地面站未连接预览实机估计实飞原始回放暂停完成等待启动"
    "模拟仿真值简化场景相对展示未配准示意未知转速云台植株机型选择手动"
    "还原机载或飞控中断多个状态源冲突超时失效定位就绪任务坐标姿态无效"
    "同一坐标系的有效样本停更接收时钟异常位姿缺失间隔过长录像记录"
    "外观下视装配运行视频识别校验轨迹角度航向控制参考延迟不可用"
    "绑定地图变化版本错误可信误差匹配模板禁止据此判定实际安全"
    "残差手动锚点多配准相对未核验复核失效原因撤销位置同段独立现场确认"
    "科研采集排队观察降帧"
)
FAMILY = "Bay Sans SC"
# Keep the previously shipped Chinese repertoire for existing saved presets.
# A fixed list keeps rebuilds independent of earlier --extra inputs.
BASELINE_HAN = (
    "一三上下不与两中为主义于云互交人仅仍从他仰件仿会传位低住体何作使例侧便保信俯值停像光入全六共关其"
    "具内写决准减几出分切制刷前力功加动包区升半单占卡即厂原参及双反取变口只可台右号合同后向含启周和响"
    "器回围固图在地场均块垂型培境增处备复外多天失头始字存完官定实密富察对射将少局层屏展巡工左已布帧常"
    "幕并序库应度廓延建开式当录形影径微德心快态性恢息感或房手打扩拖拟择持按换据探接控提搭摄撕播操收改"
    "放效散数整文新方旋无时明显晕景晰暂暗曲更最有未本机束条板果枢架染查标株样根格栽框桌档检植模次止正"
    "此步段每比气求江池沿法泛流浙消深清渲滑滚灯点焦照片物状独率环现理生用由电画畅留的目直相看真短研硬"
    "确示离种科秒积称移程空穿窗立简算米精索级线细结绕绘继续维编缩网置翼联能自至节荷莓菜藏行衡表被裂要"
    "观视览角解认议记设说请读调负败质起距跟路踪转轮软轴载较辑输辨边运近返还进远连迟追退适选通速道部配"
    "采重量钟键镜长闭间阳阴际降限随隐隔雾需露面页顶预风飞首驶驻驾验高黑默鼠"
)
# Sans2.004, static Simplified Chinese OTFs. Never use an installed system font.
REVISION = "523d033d6cb47f4a80c58a35753646f5c3608a78"
URL = f"https://raw.githubusercontent.com/notofonts/noto-cjk/{REVISION}/Sans/OTF/SimplifiedChinese"
ORIGINALS = {
    "Regular": "2c76254f6fc379fddfce0a7e84fb5385bb135d3e399294f6eeb6680d0365b74b",
    "Bold": "b5f0d1a190a7f9b43c310a8850630af12553df32c4c050543f9059732d9b4c0a",
}


def repertoire(extra):
    # Preserve the original keyboard, unit and navigation symbols even if a menu
    # no longer mentions them literally. Include full-width and CJK punctuation.
    codes = set(range(0x20, 0x7F)) | set(range(0xFF01, 0xFF5F)) | set(range(0x3000, 0x3040))
    codes.update(map(ord, BASELINE_HAN + TWIN_HAN))
    codes.update(map(ord, "\u00a0©®°℃±×÷≈≤≥≠∞㎡㎜㎝²³μµπΔαβγλσΩ·–—―…‘’“”•‧‹›↓↑→←↖↗↘↙↔⇅↕−✓▶◀▼▲△▽⊕⊖★☆●○◆◇■□‥‰"))
    paths = [p for p in SOURCE.rglob("*") if p.suffix.lower() in {".cpp", ".h", ".hpp", ".inl"}]
    if not paths:
        raise ValueError(f"No C++ source under {SOURCE}")
    for path in paths + extra:
        text = path.read_text(encoding="utf-8-sig")
        codes.update(ord(c) for c in text if c.isprintable())
        for escaped in re.findall(r"\\(?:u([0-9a-fA-F]{4})|U([0-9a-fA-F]{8}))", text):
            value = int("".join(escaped), 16)
            if chr(value).isprintable():
                codes.add(value)
    return codes


def require_glyphs(font, codes, name):
    cmap = font.getBestCmap()
    missing = sorted(c for c in codes if cmap.get(c, ".notdef") == ".notdef")
    if missing:
        sample = " ".join(f"U+{c:04X}" for c in missing[:30])
        raise ValueError(f"{name}: missing {len(missing)} characters: {sample}")


def build(style, codes, local):
    name = f"NotoSansCJKsc-{style}.otf"
    if local:
        data = (local / name).read_bytes()
    else:
        with urlopen(f"{URL}/{name}", timeout=90) as response:
            data = response.read()
    if hashlib.sha256(data).hexdigest() != ORIGINALS[style]:
        raise ValueError(f"Unexpected SHA-256 for {name}, use official Sans2.004")
    with TTFont(BytesIO(data), recalcTimestamp=False) as font:
        require_glyphs(font, codes, name)
        options = subset.Options()
        options.notdef_outline = True
        # Older fontTools defaults drop the upstream licence and licence URL.
        options.name_IDs = sorted(set(options.name_IDs) | {13, 14})
        worker = subset.Subsetter(options=options)
        worker.populate(unicodes=codes)
        worker.subset(font)

        # Rename the OpenType and embedded CFF faces, including CID font
        # dictionaries. Preserve upstream copyright, authors and OFL metadata.
        ps = f"BaySansSC-{style}"
        full = f"{FAMILY} {style}"
        for key, value in {1: FAMILY, 2: style, 3: f"2.004;{ps}", 4: full, 6: ps}.items():
            font["name"].setName(value, key, 3, 1, 0x409)
        cff = font["CFF "].cff
        cff.fontNames = [ps]
        face = cff.topDictIndex[0]
        face.FamilyName, face.FullName = FAMILY, full
        for fd in face.FDArray:
            fd.FontName = ps + "-" + fd.FontName.rsplit("-", 1)[1]

        result = BytesIO()
        font.save(result)
        return result.getvalue()


def audit(style, data, codes):
    with TTFont(BytesIO(data)) as font:
        require_glyphs(font, codes, style)
        get = font["name"].getDebugName
        cff = font["CFF "].cff
        if (get(1), get(2), get(6)) != (FAMILY, style, f"BaySansSC-{style}") or (
            cff.fontNames != [get(6)] or cff.topDictIndex[0].FamilyName != FAMILY
        ):
            raise ValueError(f"{style}: invalid Bay Sans SC family or style")
        if "Adobe" not in (get(0) or "") or "SIL Open Font License" not in (get(13) or ""):
            raise ValueError(f"{style}: missing original copyright or licence")
    print(f"{style}: {len(codes)} required characters, {len(data)} bytes, {hashlib.sha256(data).hexdigest()}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--check", action="store_true", help="audit current subsets without network access")
    mode.add_argument("--source", type=Path, help="folder containing both unmodified NotoSansCJKsc OTFs")
    mode.add_argument("--download", action="store_true", help="fetch both pinned OTFs from notofonts/noto-cjk")
    parser.add_argument("--extra", type=Path, action="append", default=[], help="also include this UTF-8 text")
    args = parser.parse_args()
    if "SIL OPEN FONT LICENSE Version 1.1" not in (OUTPUT / "OFL.txt").read_text(encoding="utf-8"):
        raise ValueError("Missing Explore/OFL.txt attribution")
    codes = repertoire(args.extra)
    candidates = {}
    for style in ORIGINALS:
        path = OUTPUT / f"{style}.otf"
        data = path.read_bytes() if args.check else build(style, codes, args.source)
        audit(style, data, codes)
        candidates[path] = data
    if not args.check:
        # Validate both weights before touching either output. Keep temporary
        # files outside Explore so the packager cannot collect a partial font.
        with tempfile.TemporaryDirectory(dir=OUTPUT.parent) as temp:
            for path, data in candidates.items():
                if not path.exists() or data != path.read_bytes():
                    staged = Path(temp) / path.name
                    staged.write_bytes(data)
                    staged.replace(path)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError) as error:
        raise SystemExit(f"menu_fonts: {error}") from None
