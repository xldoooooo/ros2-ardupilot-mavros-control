# 中文菜单字体

[menu_fonts.py](menu_fonts.py) 为 StrawberrySim 的原生 Slate 界面生成 Bay Sans SC 两种字重。字体文件及 [OFL.txt](StrawberrySim/Content/Explore/OFL.txt) 已放在 Content/Explore，运行游戏无需安装字体或 Python。

来源是 [Noto Sans CJK Sans2.004](https://github.com/notofonts/noto-cjk/releases/tag/Sans2.004) 的[简体中文静态 OTF](https://github.com/notofonts/noto-cjk/tree/523d033d6cb47f4a80c58a35753646f5c3608a78/Sans/OTF/SimplifiedChinese)。脚本固定上游提交和两个 SHA-256，检查原件后执行子集化，改写 OpenType 和 CFF 的字体名称，保留作者、版权与 SIL OFL 1.1 信息。

## 复跑

在仓库根目录用项目 Python。HZ 验证版本为 CPython 3.12、fontTools 4.69.1。如开发环境缺少该包，使用同一解释器安装 fonttools==4.69.1。

~~~powershell
$py = 'F:\UE\Workspace\Env9\Scripts\python.exe'
& $py -B -m visual_simulation.ue.menu_fonts --check
~~~

检查会读取插件 Source 下的 C++ 源文件和头文件，收录其中可显示的 Unicode 字符，并保留旧版菜单汉字、可打印 ASCII、全角标点、中文标点及常用计量符号。检查无需网络或原始 OTF。发现缺字时，可选择下列任一方式重建，再复查并重新打包。

~~~powershell
# 使用本地原件目录，包含 NotoSansCJKsc-Regular.otf 与 NotoSansCJKsc-Bold.otf。
& $py -B -m visual_simulation.ue.menu_fonts --source 'F:\UE\Tools\NotoSansCJKsc-2.004'

# 或直接下载经 SHA-256 校验的固定版本，不保留整套原件。
& $py -B -m visual_simulation.ue.menu_fonts --download
~~~

运行时从外部方案读取的自定义文字可能不在源码里。可在重建和检查命令后追加可重复的 `--extra <UTF-8文本文件>` 参数。若原始字体本身缺字，脚本会报出码点，保留当前字体。提交时只提交两份子集和对应代码及文档，整套原件与用户输入文件留在工作区外。
