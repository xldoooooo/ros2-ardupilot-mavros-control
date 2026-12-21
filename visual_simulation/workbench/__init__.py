"""Optional PySide6 workbench. Importing the simulation core never loads Qt."""


def run(scene="standard", camera="refresh", record=None) -> int:
    """Open the editor or a saved experiment without starting a flight process."""
    import os

    if not any(os.environ.get(key) for key in ("DISPLAY", "WAYLAND_DISPLAY", "QT_QPA_PLATFORM")):
        raise RuntimeError("工作台需要图形会话。无窗口环境可使用 run、export 等命令。")
    from PySide6.QtWidgets import QApplication

    from .window import WorkbenchWindow

    app = QApplication.instance() or QApplication([])
    window = WorkbenchWindow(scene=scene, camera=camera, record=record)
    window.show()
    return app.exec()
