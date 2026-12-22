"""地面站浅色工程主题与统一视觉常量。"""

from __future__ import annotations

from pathlib import Path

from PySide6.QtGui import QColor, QPalette
from PySide6.QtWidgets import QApplication


# 低饱和工程配色；危险色只用于真实警告和高风险动作。
COLORS = {
    "background": "#edf3f8",
    "surface": "#ffffff",
    "surface_alt": "#f2f6fa",
    "border": "#d1deeb",
    "border_strong": "#afc3d6",
    "text": "#102e49",
    "muted": "#516b84",
    "accent": "#09679e",
    "accent_hover": "#08547f",
    "success": "#08745f",
    "success_hover": "#1b5c44",
    "success_soft": "#e4f5f0",
    "warning": "#946200",
    "warning_soft": "#fff4d6",
    "danger": "#ad372d",
    "danger_hover": "#87271f",
    "danger_soft": "#fbe9e7",
    "disabled": "#98a4b1",
}

# 使用模块旁的 SVG，避免桌面主题差异导致步进箭头缺失或显示成残缺线段。
_ASSET_DIR = Path(__file__).with_name("assets")
_SPIN_UP_ICON = (_ASSET_DIR / "chevron-up.svg").as_posix()
_SPIN_DOWN_ICON = (_ASSET_DIR / "chevron-down.svg").as_posix()


STYLE_SHEET = f"""
QWidget {{
    color: {COLORS['text']};
    font-family: "Noto Sans CJK SC", "Noto Sans", "DejaVu Sans", sans-serif;
    font-size: 10pt;
}}
QMainWindow {{
    background: transparent;
}}
QWidget#centralRoot {{
    background: {COLORS['background']};
}}
QFrame#outerWindowFrame {{
    background: {COLORS['surface_alt']};
    border: 1px solid #8595a5;
    border-radius: 8px;
}}
QFrame#subpanelWindowFrame {{
    background: {COLORS['surface_alt']};
    border: 1px solid #8595a5;
    border-radius: 8px;
}}
QFrame#outerWindowFrame[windowMaximized="true"],
QFrame#subpanelWindowFrame[windowMaximized="true"] {{
    border-radius: 0;
}}
QFrame#subpanelTitleBar {{
    background: {COLORS['surface']};
    border: none;
    border-bottom: 1px solid {COLORS['border']};
}}
QLabel#subpanelWindowTitle {{
    color: {COLORS['text']};
    font-size: 11pt;
    font-weight: 700;
}}
QFrame#windowSurface {{
    background: {COLORS['surface_alt']};
    border: none;
    border-radius: 0;
}}
QMessageBox#shadowMessageBox {{
    background: transparent;
}}
QFrame#dialogSurface {{
    background: {COLORS['surface']};
    border: 1px solid #8595a5;
    border-radius: 8px;
}}
QFrame#dialogTitleBar {{
    background: transparent;
    border: none;
    border-bottom: 1px solid {COLORS['border']};
}}
QLabel#dialogTitle {{
    font-size: 11pt;
    font-weight: 700;
    color: {COLORS['text']};
}}
QFrame#card, QFrame#statusBadge, QFrame#activityBanner {{
    background: {COLORS['surface']};
    border: 1px solid {COLORS['border']};
    border-radius: 4px;
}}
QLabel#windowTitle {{
    font-size: 18pt;
    font-weight: 700;
    color: {COLORS['text']};
}}
QLabel#statusValue {{
    font-size: 9pt;
    font-weight: 700;
}}
QLabel#environmentChip {{
    min-height: 24px;
    padding: 3px 10px;
    color: {COLORS['accent']};
    background: #e8f1f7;
    border: 1px solid #b9cfdf;
    border-radius: 4px;
    font-weight: 700;
}}
QLabel#windowSubtitle, QLabel#mutedLabel, QLabel#cardSubtitle {{
    color: {COLORS['muted']};
}}
QLabel#cardTitle {{
    font-size: 11pt;
    font-weight: 700;
    color: {COLORS['text']};
}}
QLabel#missionSummary {{
    color: {COLORS['accent']};
    font-weight: 600;
}}
QLabel#routeWarning {{
    background: {COLORS['warning_soft']};
    padding: 4px 10px;
    color: {COLORS['warning']};
    border-radius: 3px;
}}
QPushButton[viewTab="true"], QPushButton#parametersButton {{
    color: {COLORS['muted']};
    background: transparent;
    border: 1px solid transparent;
    min-height: 24px;
    padding: 2px 10px;
}}
QPushButton[viewTab="true"]:disabled {{ background: transparent; border-color: transparent; color: {COLORS['disabled']}; }}
QPushButton[viewTab="true"]:checked, QPushButton#parametersButton:checked {{
    background: white;
    border-color: {COLORS['border']};
    color: {COLORS['accent']};
}}
QPushButton[viewTab="true"]:hover, QPushButton#parametersButton:hover {{
    background: #e4f1fb;
    border-color: #adc9de;
}}
QTableWidget#waypointTable {{
    border: none;
    selection-background-color: #e3f1fc;
    selection-color: #074d7e;
}}
QTableWidget#waypointTable::item {{
    border-bottom: 1px solid #dbe5ee;
}}
QTableWidget#waypointTable QHeaderView::section {{
    background: white;
    color: {COLORS['muted']};
    border: none;
    border-bottom: 1px solid {COLORS['border']};
}}
QLabel#waypointMethodLabel {{
    color: {COLORS['muted']};
    font-size: 8.5pt;
    font-weight: 700;
}}
QLabel#cardHelpIcon {{
    color: {COLORS['accent']};
    background: #e8f1f7;
    border: 1px solid #9dbbd0;
    border-radius: 9px;
    font-size: 9pt;
    font-weight: 700;
}}
QLabel#metricValue {{
    font-family: "DejaVu Sans Mono", monospace;
    font-size: 10pt;
    font-weight: 600;
}}
QLabel#manualStatusChip {{
    min-height: 25px;
    padding: 2px;
    background: {COLORS['surface_alt']};
    border: 1px solid {COLORS['border']};
    border-radius: 3px;
    font-size: 8.5pt;
    font-weight: 700;
}}
QLabel#manualStatusChip[tone="good"] {{
    color: {COLORS['success']};
    background: {COLORS['success_soft']};
    border-color: #a8cbbb;
}}
QLabel#manualStatusChip[tone="warning"] {{
    color: {COLORS['warning']};
    background: {COLORS['warning_soft']};
    border-color: #dec789;
}}
QLabel#manualStatusChip[tone="bad"] {{
    color: {COLORS['danger']};
    background: {COLORS['danger_soft']};
    border-color: #dda69f;
}}
QFrame[joystickDeck="true"] {{
    background: #f8fafb;
    border: 1px solid {COLORS['border_strong']};
    border-radius: 16px;
}}
QWidget#joystickCenterControls {{
    background: transparent;
}}
QPushButton[manualActive="true"] {{
    color: white;
    background: {COLORS['accent']};
    border-color: {COLORS['accent_hover']};
}}
QFrame#manualSummaryMetric {{
    background: white;
    border: none;
    border-right: 1px solid {COLORS['border']};
}}
QLabel#manualSummaryTitle, QLabel#manualSummaryUnit {{
    color: {COLORS['muted']};
    font-size: 8.5pt;
}}
QLabel#manualSummaryValue {{
    color: {COLORS['text']};
    font-family: "DejaVu Sans Mono", monospace;
    font-size: 16pt;
    font-weight: 700;
}}
QWidget[compact="true"] QLabel#manualSummaryValue {{ font-size: 12pt; }}
QToolButton#engineeringTelemetryToggle {{
    min-height: 24px;
    padding: 2px 7px;
    color: {COLORS['muted']};
    background: transparent;
    border: 1px solid transparent;
    border-radius: 3px;
    font-weight: 600;
}}
QToolButton#engineeringTelemetryToggle:hover {{
    color: {COLORS['accent']};
    background: #e8f1f7;
    border-color: #b9cfdf;
}}
QLabel#shortcutHint {{
    color: {COLORS['muted']};
    font-size: 9pt;
}}
QFrame#statusBadge {{
    background: transparent;
    border: none;
}}
QFrame#statusBadge[tone="good"] QLabel#statusValue,
QLabel#manualSummaryValue[tone="good"] {{ color: {COLORS['success']}; }}
QFrame#statusBadge[tone="warn"] QLabel#statusValue,
QLabel#manualSummaryValue[tone="warning"] {{ color: {COLORS['warning']}; }}
QFrame#statusBadge[tone="bad"] QLabel#statusValue,
QLabel#manualSummaryValue[tone="bad"] {{ color: {COLORS['danger']}; }}
QFrame#statusBadge[tone="accent"] QLabel#statusValue {{ color: {COLORS['accent']}; }}
QLabel#stationTitle {{ font-size: 12pt; font-weight: 700; }}
QFrame#manualEngineeringPanel {{
    background: white;
    border: 1px solid {COLORS['border']};
    border-radius: 5px;
}}
QWidget#windowControlStrip QPushButton[compact="true"] {{
    background: transparent;
    border-color: transparent;
    color: {COLORS['text']};
    padding: 3px 12px;
}}
QWidget#windowControlStrip QPushButton[compact="true"]:disabled {{ color: {COLORS['disabled']}; }}
QWidget#windowControlStrip QPushButton[compact="true"]:hover {{
    background: #e7f2fa;
    color: {COLORS['accent']};
}}
QWidget#windowControlStrip QPushButton#exitButton {{ color: {COLORS['danger']}; }}
QPushButton:focus, QToolButton:focus {{ border-color: {COLORS['accent']}; }}
QFrame#activityBanner[activityState="idle"] {{
    background: #e4f1fb; border-color: {COLORS['border']};
}}
QFrame#activityBanner[activityState="busy"] {{
    background: #eaf2f8; border-color: #b9cfdf;
}}
QFrame#activityBanner[activityState="success"] {{
    background: #e8f6ee; border-color: #a7d9bc;
}}
QFrame#activityBanner[activityState="error"] {{
    background: {COLORS['danger_soft']}; border-color: #dda69f;
}}
QMenuBar {{
    background: {COLORS['surface']};
    border-bottom: 1px solid {COLORS['border']};
    border-top-left-radius: 7px;
    border-top-right-radius: 7px;
    padding: 2px 6px;
}}
QMenuBar::item {{ padding: 5px 10px; border-radius: 3px; }}
QMenuBar::item:selected {{ background: #e2ebf2; }}
QMenu {{
    background: {COLORS['surface']};
    border: 1px solid {COLORS['border_strong']};
    padding: 5px;
}}
QMenu::item {{ padding: 6px 28px 6px 24px; border-radius: 3px; }}
QMenu::item:selected {{ background: #dcebf5; }}
QMenu::separator {{ height: 1px; background: {COLORS['border']}; margin: 4px 7px; }}
QPushButton {{
    min-height: 34px;
    padding: 4px 12px;
    background: {COLORS['surface_alt']};
    border: 1px solid {COLORS['border_strong']};
    border-radius: 3px;
    font-weight: 600;
}}
QPushButton:hover {{ background: #e8edf1; border-color: #82909e; }}
QPushButton:pressed {{ background: #dde4e9; }}
QPushButton:disabled {{
    color: {COLORS['disabled']};
    background: #edf0f2;
    border-color: #dbe0e5;
}}
QPushButton[role="primary"] {{
    color: white;
    background: {COLORS['accent']};
    border-color: {COLORS['accent']};
}}
QPushButton[role="success"] {{
    color: white;
    background: {COLORS['success']};
    border-color: {COLORS['success']};
}}
QPushButton[role="success"]:hover {{
    background: {COLORS['success_hover']};
    border-color: {COLORS['success_hover']};
}}
QPushButton[role="danger"] {{
    color: white;
    background: {COLORS['danger']};
    border-color: {COLORS['danger']};
}}
QPushButton[role="danger"]:hover {{
    background: {COLORS['danger_hover']};
    border-color: {COLORS['danger_hover']};
}}
QPushButton[role="primary"]:hover {{
    background: {COLORS['accent_hover']};
    border-color: {COLORS['accent_hover']};
}}
QPushButton[role="primary"]:disabled,
QPushButton[role="success"]:disabled,
QPushButton[role="danger"]:disabled {{
    color: {COLORS['disabled']};
    background: #edf0f2;
    border-color: #dbe0e5;
}}
QPushButton[compact="true"] {{ min-height: 28px; padding: 2px 9px; }}
QPushButton#disconnectHardwareButton, QPushButton#stopSimulationButton {{
    color: {COLORS['muted']};
    background: white;
    border: 1px solid {COLORS['border']};
}}
QPushButton#disconnectHardwareButton:hover, QPushButton#stopSimulationButton:hover {{
    color: {COLORS['danger']};
    background: {COLORS['danger_soft']};
}}
QPushButton#simulationButton,
QPushButton#hardwareButton {{
    padding: 4px;
}}
QPushButton#originSettingsButton,
QPushButton#communicationTestButton {{
    padding: 0;
}}
QPushButton#moveWaypointUpButton,
QPushButton#moveWaypointDownButton,
QPushButton#removeWaypointButton,
QPushButton[tableIcon="true"] {{
    min-height: 26px;
    max-height: 26px;
    padding: 0;
}}
QPushButton#addWaypointButton,
QPushButton#addCurrentWaypointButton,
QPushButton#addTagButton {{
    min-height: 26px;
    max-height: 26px;
    min-width: 26px;
    max-width: 26px;
    padding: 0;
    background: white;
    font-size: 14pt;
    font-weight: 700;
}}
QPushButton#addWaypointButton:hover,
QPushButton#addCurrentWaypointButton:hover,
QPushButton#addTagButton:hover {{ background: #edf3f7; }}
QPushButton#previewWaypointButton,
QPushButton#importWaypointButton,
QPushButton#exportWaypointButton {{ background: white; }}
QPushButton#previewWaypointButton:hover,
QPushButton#importWaypointButton:hover,
QPushButton#exportWaypointButton:hover {{ background: #edf3f7; }}
QPushButton#addWaypointButton:disabled,
QPushButton#addCurrentWaypointButton:disabled,
QPushButton#addTagButton:disabled {{
    color: {COLORS['disabled']};
    background: #edf0f2;
    border-color: #dbe0e5;
}}
QPushButton#previewWaypointButton:disabled,
QPushButton#importWaypointButton:disabled,
QPushButton#exportWaypointButton:disabled {{
    color: {COLORS['disabled']};
    background: #edf0f2;
    border-color: #dbe0e5;
}}
QPushButton#originSettingsButton {{
    font-size: 14pt;
}}
QPushButton[windowControl="true"] {{
    min-height: 25px;
    max-height: 25px;
    min-width: 28px;
    padding: 0;
    background: transparent;
    border: 1px solid transparent;
    border-radius: 3px;
    font-size: 12pt;
}}
QPushButton[windowControl="true"]:hover {{
    background: #dfe7ed;
    border-color: {COLORS['border']};
}}
QPushButton[closeControl="true"]:hover {{
    color: white;
    background: {COLORS['danger']};
    border-color: {COLORS['danger']};
}}
QLineEdit, QComboBox {{
    min-height: 30px;
    padding: 2px 7px;
    background: white;
    border: 1px solid {COLORS['border_strong']};
    border-radius: 3px;
    selection-background-color: {COLORS['accent']};
}}
QComboBox#manualCoordinateMode {{
    min-height: 26px;
    max-height: 26px;
    min-width: 96px;
}}
QComboBox[sensitivityControl="true"] {{
    min-height: 24px;
    max-height: 24px;
    padding: 1px 5px;
    font-size: 8.5pt;
}}
QLineEdit#logSearchInput {{ min-height: 28px; max-height: 28px; }}
QDoubleSpinBox {{
    min-height: 30px;
    padding: 2px 25px 2px 7px;
    background: white;
    border: 1px solid {COLORS['border_strong']};
    border-radius: 3px;
    selection-background-color: {COLORS['accent']};
}}
QDoubleSpinBox[waypointCoordinate="true"]:enabled {{ background: white; }}
QDoubleSpinBox[waypointCoordinate="true"] {{
    min-height: 22px;
    max-height: 22px;
}}
QLineEdit:disabled, QComboBox:disabled, QDoubleSpinBox:disabled {{
    color: {COLORS['disabled']};
    background: #edf0f2;
    border-color: #dbe0e5;
}}
QLineEdit:focus, QComboBox:focus {{
    border: 2px solid {COLORS['accent']};
    padding: 1px 6px;
}}
QDoubleSpinBox:focus {{
    border: 2px solid {COLORS['accent']};
    padding: 1px 24px 1px 6px;
}}
QDoubleSpinBox::up-button, QDoubleSpinBox::down-button {{
    subcontrol-origin: border;
    width: 20px;
    background: #e8edf2;
    border-left: 1px solid {COLORS['border_strong']};
}}
QDoubleSpinBox::up-button {{
    subcontrol-position: top right;
    border-bottom: 1px solid {COLORS['border']};
    border-top-right-radius: 3px;
}}
QDoubleSpinBox::down-button {{
    subcontrol-position: bottom right;
    border-bottom-right-radius: 3px;
}}
QDoubleSpinBox::up-button:hover, QDoubleSpinBox::down-button:hover {{
    background: #d6e2eb;
}}
QDoubleSpinBox::up-button:pressed, QDoubleSpinBox::down-button:pressed {{
    background: #c8d7e2;
}}
QDoubleSpinBox::up-arrow {{
    image: url("{_SPIN_UP_ICON}");
    width: 12px;
    height: 8px;
}}
QDoubleSpinBox::down-arrow {{
    image: url("{_SPIN_DOWN_ICON}");
    width: 12px;
    height: 8px;
}}
QDoubleSpinBox[compactValueInput="true"] {{
    padding: 2px 3px;
    font-size: 9pt;
}}
QDoubleSpinBox[compactValueInput="true"]:focus {{
    padding: 1px 2px;
}}
QDoubleSpinBox[compactValueInput="true"]::up-button,
QDoubleSpinBox[compactValueInput="true"]::down-button {{ width: 13px; }}
QDoubleSpinBox[compactValueInput="true"]::up-arrow,
QDoubleSpinBox[compactValueInput="true"]::down-arrow {{
    width: 9px;
    height: 6px;
}}
QDoubleSpinBox:disabled::up-button,
QDoubleSpinBox:disabled::down-button {{
    background: #e3e7ea;
    border-color: #dbe0e5;
}}
QCheckBox {{ spacing: 5px; }}
QCheckBox#logLevelDebug, QCheckBox#logLevelInfo,
QCheckBox#logLevelWarn, QCheckBox#logLevelError {{
    padding: 3px 6px;
    background: {COLORS['surface_alt']};
    border: 1px solid {COLORS['border']};
    border-radius: 3px;
    font-family: "DejaVu Sans Mono", monospace;
    font-weight: 700;
}}
QCheckBox#logLevelDebug {{ color: {COLORS['muted']}; }}
QCheckBox#logLevelInfo {{ color: {COLORS['text']}; }}
QCheckBox#logLevelWarn {{ color: {COLORS['warning']}; }}
QCheckBox#logLevelError {{ color: {COLORS['danger']}; }}
QProgressBar {{
    min-height: 23px;
    background: #e7ebef;
    border: 1px solid {COLORS['border_strong']};
    border-radius: 3px;
    text-align: center;
}}
QProgressBar::chunk {{ background: {COLORS['accent']}; border-radius: 2px; }}
QProgressBar#waypointProgress::chunk {{
    background: {COLORS['success']};
    border-radius: 2px;
}}
QTableWidget, QTextEdit {{
    background: white;
    alternate-background-color: {COLORS['surface_alt']};
    border: 1px solid {COLORS['border']};
    border-radius: 2px;
    gridline-color: #e2e6ea;
    selection-background-color: #dcebf5;
    selection-color: {COLORS['text']};
}}
QHeaderView::section {{
    background: #e7ebef;
    border: none;
    border-right: 1px solid {COLORS['border']};
    border-bottom: 1px solid {COLORS['border_strong']};
    padding: 7px;
    font-weight: 700;
}}
QTableWidget#waypointTable QHeaderView::section,
QTableWidget#tagConfigTable QHeaderView::section {{ padding: 2px 5px; }}
QMenu#downwardComboPopup {{
    background: white;
    border: 1px solid {COLORS['border_strong']};
    padding: 2px;
}}
QMenu#downwardComboPopup::item {{
    min-height: 24px;
    padding: 5px 22px 5px 9px;
}}
QMenu#downwardComboPopup::item:selected {{
    background: #dcebf5;
    color: {COLORS['text']};
}}
QScrollArea {{ border: none; background: transparent; }}
QTabWidget::pane {{
    border: none;
    top: -1px;
}}
QTabBar::tab {{
    min-height: 31px;
    padding: 3px 15px;
    margin-right: 3px;
    background: #dde3e8;
    border: 1px solid {COLORS['border']};
    border-bottom: 2px solid {COLORS['border_strong']};
}}
QTabBar::tab:selected {{
    background: {COLORS['surface']};
    border-bottom: 2px solid {COLORS['accent']};
    font-weight: 700;
}}
QSplitter::handle {{ background: transparent; }}
QSplitter::handle:hover {{ background: #a8c7df; }}
QSplitter::handle:horizontal {{ width: 5px; }}
QSplitter::handle:vertical {{ height: 5px; }}
QScrollBar:vertical {{ background: #edf0f2; width: 11px; margin: 0; }}
QScrollBar::handle:vertical {{ background: #afc3d6; min-height: 28px; }}
QScrollBar:horizontal {{ background: #edf0f2; height: 11px; margin: 0; }}
QScrollBar::handle:horizontal {{ background: #afc3d6; min-width: 28px; }}
QStatusBar {{
    background: #e1e6ea;
    color: {COLORS['muted']};
    border-bottom-left-radius: 7px;
    border-bottom-right-radius: 7px;
}}
QToolTip {{ background: #243342; color: white; border: none; padding: 5px; }}
"""


def apply_theme(application: QApplication) -> None:
    """应用 Fusion 风格、浅色调色板和工程软件样式表。"""
    application.setStyle("Fusion")
    palette = QPalette()
    palette.setColor(QPalette.ColorRole.Window, QColor(COLORS["background"]))
    palette.setColor(QPalette.ColorRole.Base, QColor(COLORS["surface"]))
    palette.setColor(QPalette.ColorRole.Text, QColor(COLORS["text"]))
    palette.setColor(QPalette.ColorRole.WindowText, QColor(COLORS["text"]))
    palette.setColor(QPalette.ColorRole.Button, QColor(COLORS["surface_alt"]))
    palette.setColor(QPalette.ColorRole.ButtonText, QColor(COLORS["text"]))
    palette.setColor(QPalette.ColorRole.Highlight, QColor(COLORS["accent"]))
    palette.setColor(QPalette.ColorRole.HighlightedText, QColor("#ffffff"))
    application.setPalette(palette)
    application.setStyleSheet(STYLE_SHEET)
