"""把共用配对面板嵌入离线 HTML，生成对方平台和双方交流用压缩包。"""

from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

SOURCE = Path(__file__).resolve().parent
EXPORT = SOURCE.parents[1] / "export"
BRIEF = EXPORT / "inspection-brief"

GUIDE = """智慧巡检平台 | 设备更换离线演示

解压后使用 Chrome 或 Edge 打开 index.html。无需安装服务。
全部数据仅在页面中模拟。刷新可重置，不连接设备，不读写现场文件。

一、更换实体地面站
打开「设备管理」，在富阳 1 号车间的西区站 ST001 选择「模拟离线」。
点击「更换设备」，选择在线备用设备 gcs008，确认原站停用并更换。
进入现场核验，选中 uav002，依次选择「重新授权本站」「模拟确认配对」「只读核对」。
点击「现场核验」，模拟确认人工读盘、核对配置后恢复派单。
逻辑站号、航线、计划、历史任务不变，旧地面站已解绑。

二、更换故障飞机
刷新至初始状态。在「巡检调度」进入「地面站工作台」和「飞机配对与换机」。
点击「模拟 uav002 故障」，选 uav004 备用机，或选 uav001 新机并先配对。
依次点击「只读核对」「设为本站目标」「模拟确认换机」，完成现场核验。
如需同时更换两台设备，可在更换地面站后的现场核验中模拟原飞机故障，再选新机。

三、核对业务
返回调度页，检查站点和航线，创建模拟任务查看回执。
「场景总览」可切换工厂和车间。「新增航线」可按场地坐标录入巡检需求。
配置只由现场人员从原硬盘人工读取。页面没有自动迁移、真实授权或飞行功能。
"""


def standalone(name: str) -> str:
    """仅内嵌本项目的共享脚本，输出页面不依赖相对路径。"""
    html = (SOURCE / f"{name}-demo.html").read_text(encoding="utf-8")
    script = (SOURCE / "aircraft-pairing.js").read_text(encoding="utf-8")
    tag = '<script src="aircraft-pairing.js"></script>'
    if html.count(tag) != 1 or "</script" in script.lower():
        raise ValueError(f"请检查 {name} 的脚本引入和结束标记")
    return html.replace(tag, f"<script>\n{script}</script>").replace(
        "script-src 'self' 'unsafe-inline'", "script-src 'unsafe-inline'"
    )


def main() -> None:
    BRIEF.mkdir(parents=True, exist_ok=True)
    platform = standalone("platform")
    field = standalone("inspection")
    (BRIEF / "上位机巡检平台演示.html").write_text(platform, encoding="utf-8")
    (BRIEF / "巡检系统对接演示.html").write_text(field, encoding="utf-8")
    for name, both in [("上位机巡检平台-前端演示", False), ("巡检双方前端演示", True)]:
        guide = GUIDE
        with ZipFile(EXPORT / f"{name}.zip", "w", ZIP_DEFLATED) as archive:
            archive.writestr("index.html", platform)
            if both:
                archive.writestr("现场设备与系统对接.html", field)
                guide += """
另一个页面「现场设备与系统对接.html」的「设备绑定」可单独演示飞机故障、配对和切换。
两页各自保留示例状态，跨角色连续操作请在 index.html 内完成。
"""
            archive.writestr("使用说明.txt", guide.replace("\n", "\r\n").encode("utf-8-sig"))


if __name__ == "__main__":
    main()
