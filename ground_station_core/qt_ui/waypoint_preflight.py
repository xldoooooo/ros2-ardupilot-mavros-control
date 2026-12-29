"""手动起飞前的航点告警。短列表沿用普通提示，长列表显示可滚动正文。"""

from collections.abc import Callable

from PySide6.QtWidgets import QDialogButtonBox, QMessageBox, QPlainTextEdit


def warn_waypoint_errors(
    errors: list[str], *, show_notice: Callable[[str, str, QMessageBox.Icon], None],
    message_box: Callable[[str, str, QMessageBox.Icon], QMessageBox],
) -> None:
    """只弹一次警告。关闭方式不参与后续起飞确认。"""
    if not errors:
        return
    title = "航点任务警告"
    message = (
        f"按当前配置，航点任务无法执行，共发现 {len(errors)} 个问题。\n"
        "此提示不阻止手动飞行。关闭后继续原起飞流程。"
    )
    details = "\n".join(f"• {error}" for error in errors)
    if len(errors) <= 8:
        show_notice(title, f"{message}\n\n{details}", QMessageBox.Icon.Warning)
        return
    # 长航线用可滚动正文，避免确认按钮被挤出屏幕。
    dialog = message_box(title, message, QMessageBox.Icon.Warning)
    listing = QPlainTextEdit(details, dialog)
    listing.setReadOnly(True)
    listing.setMinimumWidth(460)
    layout = dialog.layout()
    buttons = dialog.findChild(QDialogButtonBox)
    layout.removeWidget(buttons)
    layout.addWidget(listing, layout.rowCount(), 0, 1, layout.columnCount())
    layout.addWidget(buttons, layout.rowCount(), 0, 1, layout.columnCount())
    dialog.exec()
