"""ground_station 组件模板：共享语义颜色、逻辑像素字号、控件高度、圆角与交互状态。"""

from __future__ import annotations

from pathlib import Path
from typing import NamedTuple

from PySide6.QtGui import QColor, QPalette
from PySide6.QtWidgets import QApplication


# ground_station 控件外框统一 28 个逻辑像素，QSS 内容框扣除两侧各一像素的边框。
BODY_FONT = 13
TITLE_FONT = 14
CONTROL_HEIGHT = 28
FIELD_HEIGHT = CONTROL_HEIGHT - 2
# 常驻飞行动作在窄屏与遥测等高，宽屏可扩展到两行，内容框扣除上下边框。
FLIGHT_ACTION_HEIGHT = 40
FLIGHT_ACTION_MAX_HEIGHT = 84

# 窗口、控件与内嵌小标签共用这三档圆角，阴影和手绘边缘按同一尺寸裁剪。
WINDOW_RADIUS = 4
CONTROL_RADIUS = 3
SMALL_RADIUS = 2

# 低饱和工程配色；危险色只用于真实警告和高风险动作。
COLORS = {
    "background": "#edf3f8",
    "surface": "#ffffff",
    "surface_alt": "#f2f6fa",
    "border": "#d1deeb",
    "border_strong": "#b6c9da",
    "accent_soft": "#e4f2ff",
    "inactive": "#eff4f8",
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
    "disabled": "#8194a7",
}


class EnvironmentTheme(NamedTuple):
    accent: str
    header: str
    hover: str
    watermark: str


# 仅顶部导航栏按环境着色，预览保留灰色文字标识。
ENVIRONMENT_THEMES = {
    "none": EnvironmentTheme("#566879", "#e5ebf0", "#f7f9fa", ""),
    "simulation": EnvironmentTheme("#1269a5", "#cde8fc", "#eaf6ff", "SIMULATION"),
    "hardware": EnvironmentTheme("#ad4b09", "#ffdfbd", "#fff2e4", "REAL"),
}


class ActivityColors(NamedTuple):
    text: str
    background: str
    effect: str


# 扫光和光晕使用同色系的亮色，避免半透明深色压暗文字。
ACTIVITY_COLORS = {
    "neutral": ActivityColors(COLORS["muted"], COLORS["inactive"], "#8a9bab"),
    "active": ActivityColors(COLORS["accent"], COLORS["accent_soft"], "#2d91eb"),
    "good": ActivityColors(COLORS["success"], COLORS["success_soft"], "#20ad80"),
    "warn": ActivityColors(COLORS["warning"], COLORS["warning_soft"], "#f2aa13"),
    "bad": ActivityColors(COLORS["danger"], COLORS["danger_soft"], "#ef4444"),
}


# 使用模块旁的 SVG，避免桌面主题差异导致步进箭头缺失或显示成残缺线段。
_ASSET_DIR = Path(__file__).with_name("assets")
_SPIN_UP_ICON = (_ASSET_DIR / "chevron-up.svg").as_posix()
_SPIN_DOWN_ICON = (_ASSET_DIR / "chevron-down.svg").as_posix()


STYLE_SHEET = f"""
QWidget {{
    color: {COLORS['text']};
    font-family: "Noto Sans CJK SC", "Noto Sans", "DejaVu Sans", sans-serif;
    font-size: {BODY_FONT}px;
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
    border-radius: {WINDOW_RADIUS}px;
}}
QFrame#subpanelWindowFrame {{
    background: {COLORS['surface_alt']};
    border: 1px solid #8595a5;
    border-radius: {WINDOW_RADIUS}px;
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
    font-size: {TITLE_FONT}px;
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
    border-radius: {WINDOW_RADIUS}px;
}}
QFrame#dialogTitleBar {{
    background: transparent;
    border: none;
    border-bottom: 1px solid {COLORS['border']};
}}
QLabel#dialogTitle {{
    font-size: {TITLE_FONT}px;
    font-weight: 700;
    color: {COLORS['text']};
}}
QFrame#card, QFrame#statusBadge, QFrame#activityBanner {{
    background: {COLORS['surface']};
    border: 1px solid {COLORS['border']};
    border-radius: {CONTROL_RADIUS}px;
}}
QLabel#windowTitle {{
    font-size: 23px;
    font-weight: 700;
    color: {COLORS['text']};
}}
QLabel#statusValue {{
    font-size: 12px;
    font-weight: 700;
}}
QLabel#environmentChip {{
    min-height: {FIELD_HEIGHT}px;
    padding: 0 10px;
    color: {COLORS['accent']};
    background: #e8f1f7;
    border: 1px solid #b9cfdf;
    border-radius: {CONTROL_RADIUS}px;
    font-weight: 700;
}}
QLabel#windowSubtitle, QLabel#mutedLabel, QLabel#cardSubtitle {{
    color: {COLORS['muted']};
}}
QLabel#cardTitle {{
    font-size: {TITLE_FONT}px;
    font-weight: 700;
    color: {COLORS['text']};
}}
QLabel#routeWarning {{
    background: {COLORS['warning_soft']};
    padding: 4px 10px;
    color: {COLORS['warning']};
    border-radius: {CONTROL_RADIUS}px;
}}
QPushButton[viewTab="true"], QPushButton#parametersButton {{
    color: {COLORS['muted']};
    background: transparent;
    border: 1px solid transparent;
    padding: 0 8px;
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
QLabel#waypointMethodLabel {{
    color: {COLORS['muted']};
    font-size: 12px;
    font-weight: 700;
}}
QLabel#cardHelpIcon {{
    color: {COLORS['accent']};
    background: #e8f1f7;
    border: 1px solid #9dbbd0;
    border-radius: 9px;
    font-size: 12px;
    font-weight: 700;
}}
QLabel#metricValue {{
    font-family: "DejaVu Sans Mono", monospace;
    font-size: {BODY_FONT}px;
    font-weight: 600;
}}
QLabel#manualStatusChip {{
    min-height: {FIELD_HEIGHT}px;
    padding: 0 5px;
    background: {COLORS['surface_alt']};
    border: 1px solid {COLORS['border']};
    border-radius: {CONTROL_RADIUS}px;
    font-size: 12px;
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
    border-radius: {WINDOW_RADIUS}px;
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
    font-size: 12px;
}}
QLabel#flightModeValue {{
    font-size: 14px;
    font-weight: 700;
}}
QLabel#manualSummaryValue {{
    color: {COLORS['text']};
    font-family: "DejaVu Sans Mono", monospace;
    font-size: 18px;
    font-weight: 700;
}}
QWidget[density="compact"] QLabel#manualSummaryValue {{ font-size: 15px; }}
QWidget[density="narrow"] QLabel#manualSummaryValue {{ font-size: {BODY_FONT}px; }}
QToolButton#engineeringTelemetryToggle, QToolButton#detailsOptions {{
    min-height: {FIELD_HEIGHT}px;
    max-height: {FIELD_HEIGHT}px;
    padding: 0 7px;
    color: {COLORS['muted']};
    background: transparent;
    border: 1px solid transparent;
    border-radius: {CONTROL_RADIUS}px;
    font-weight: 600;
}}
QToolButton#engineeringTelemetryToggle:hover, QToolButton#detailsOptions:hover, QToolButton#detailsOptions:checked {{
    color: {COLORS['accent']};
    background: #e8f1f7;
    border-color: #b9cfdf;
}}
QLabel#shortcutHint {{
    color: {COLORS['muted']};
    font-size: 12px;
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
QLabel#stationTitle {{ font-size: 15px; font-weight: 700; }}
QFrame#manualEngineeringPanel {{
    background: white;
    border: 1px solid {COLORS['border']};
    border-radius: {CONTROL_RADIUS}px;
}}
QFrame#detailsSection {{
    background: transparent;
    border: none;
    border-top: 1px solid {COLORS['border']};
}}
QFrame#detailsGroup {{
    background: transparent;
    border: none;
    border-left: 1px solid {COLORS['border']};
}}
QFrame#measuredRow {{
    background: #f2f8fe;
    border: none;
    border-radius: {SMALL_RADIUS}px;
}}
QLabel#detailsHeader {{
    color: {COLORS['muted']};
    font-size: 12px;
    font-weight: 600;
}}
QLabel#actualRow, QLabel#targetRow, QLabel#odinRow {{
    background: {COLORS['accent_soft']};
    color: {COLORS['accent']};
    padding: 1px 6px;
    border-radius: {SMALL_RADIUS}px;
    font-weight: 600;
}}
QLabel#odinRow {{
    background: #f2edfc;
    color: #6e489f;
}}
QLabel#targetRow {{
    background: {COLORS['surface_alt']};
    color: {COLORS['muted']};
}}
QLabel#metricValue[tone="good"] {{ color: {COLORS['success']}; }}
QLabel#metricValue[tone="warn"] {{ color: {COLORS['warning']}; }}
QLabel#metricValue[tone="bad"] {{ color: {COLORS['danger']}; }}
QWidget#windowControlStrip QPushButton[compact="true"] {{
    background: transparent;
    border-color: transparent;
    color: {COLORS['text']};
    padding: 0 10px;
}}
QWidget#windowControlStrip QPushButton[compact="true"]:disabled {{ color: {COLORS['disabled']}; }}
QWidget#windowControlStrip QPushButton#exitButton {{ color: {COLORS['danger']}; }}
QWidget#windowControlStrip QPushButton#exitButton:enabled:hover {{
    color: {COLORS['danger_hover']};
    background: {COLORS['danger_soft']};
}}
QWidget#windowControlStrip QPushButton#exitButton:focus {{ border-color: {COLORS['danger']}; }}
QPushButton:focus, QToolButton:focus {{ border-color: {COLORS['accent']}; }}
QPushButton#navigationMode {{
    padding: 0; background: {COLORS['surface_alt']}; border-color: {COLORS['border']};
}}
QPushButton#navigationMode QLabel {{
    font-size: 12px; border: none; border-radius: {SMALL_RADIUS}px;
    color: {COLORS['muted']}; background: transparent;
}}
QPushButton#navigationMode QLabel[selected="true"] {{
    color: white; background: {COLORS['accent']}; font-weight: 700;
}}
QPushButton#navigationMode:disabled QLabel[selected="true"] {{
    background: #dcebf6; color: #205b85;
}}
QPushButton#navigationMode:hover {{ border-color: {COLORS['accent']}; }}
QLabel#readiness {{ font-weight: 700; color: {COLORS['muted']}; }}
QLabel#flightFact {{ padding: 0 5px; font-weight: 600; }}
QFrame#activityBanner {{ background: {COLORS['inactive']}; border: none; }}
QMenuBar {{
    background: {COLORS['surface']};
    border-bottom: 1px solid {COLORS['border']};
    border-top-left-radius: {WINDOW_RADIUS - 1}px;
    border-top-right-radius: {WINDOW_RADIUS - 1}px;
    padding: 2px 6px;
}}
QMenuBar::item {{ padding: 5px 10px; border-radius: {CONTROL_RADIUS}px; }}
QMenuBar::item:selected {{ background: #e2ebf2; }}
QMenu {{
    background: {COLORS['surface']};
    border: 1px solid {COLORS['border_strong']};
    padding: 5px;
}}
QMenu::item {{ padding: 6px 28px 6px 24px; border-radius: {CONTROL_RADIUS}px; }}
QMenu::item:selected {{ background: #dcebf5; }}
QMenu::separator {{ height: 1px; background: {COLORS['border']}; margin: 4px 7px; }}
QPushButton {{
    min-height: {FIELD_HEIGHT}px;
    max-height: {FIELD_HEIGHT}px;
    padding: 0 10px;
    background: {COLORS['surface_alt']};
    border: 1px solid {COLORS['border_strong']};
    border-radius: {CONTROL_RADIUS}px;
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
QPushButton[compact="true"] {{ padding: 0 8px; }}
QPushButton[flightAction="true"] {{
    min-height: {FLIGHT_ACTION_HEIGHT - 2}px;
    max-height: {FLIGHT_ACTION_HEIGHT - 2}px;
    padding: 0 6px;
    font-size: 16px;
    font-weight: 700;
}}
QPushButton[flightAction="true"][tallAction="true"] {{
    max-height: {FLIGHT_ACTION_MAX_HEIGHT - 2}px;
    font-size: 18px;
}}
QPushButton#simulationButton,
QPushButton#hardwareButton {{
    padding: 0 4px;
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
    font-size: 18px;
    font-weight: 700;
}}
QPushButton#addWaypointButton:hover,
QPushButton#addCurrentWaypointButton:hover,
QPushButton#addTagButton:hover {{ background: #edf3f7; }}
QPushButton#importWaypointButton,
QPushButton#exportWaypointButton {{ background: white; }}
QPushButton#importWaypointButton:hover,
QPushButton#exportWaypointButton:hover {{ background: #edf3f7; }}
QPushButton#addWaypointButton:disabled,
QPushButton#addCurrentWaypointButton:disabled,
QPushButton#addTagButton:disabled {{
    color: {COLORS['disabled']};
    background: #edf0f2;
    border-color: #dbe0e5;
}}
QPushButton#importWaypointButton:disabled,
QPushButton#exportWaypointButton:disabled {{
    color: {COLORS['disabled']};
    background: #edf0f2;
    border-color: #dbe0e5;
}}
QPushButton#originSettingsButton {{
    font-size: 18px;
}}
QPushButton[windowControl="true"] {{
    min-height: {FIELD_HEIGHT}px;
    max-height: {FIELD_HEIGHT}px;
    min-width: 28px;
    padding: 0;
    background: transparent;
    border: 1px solid transparent;
    border-radius: {CONTROL_RADIUS}px;
    font-size: 15px;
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
QLineEdit, QComboBox, QDoubleSpinBox, QSpinBox {{
    min-height: {FIELD_HEIGHT}px;
    max-height: {FIELD_HEIGHT}px;
    padding: 0 7px;
    background: {COLORS['surface']};
    border: 1px solid {COLORS['border_strong']};
    border-radius: {CONTROL_RADIUS}px;
    selection-background-color: {COLORS['accent']};
}}
QComboBox {{ padding-right: 20px; }}
QComboBox::drop-down {{
    subcontrol-origin: border;
    subcontrol-position: center right;
    width: 20px;
    border: none;
}}
QComboBox::down-arrow {{
    image: url("{_SPIN_DOWN_ICON}");
    height: 9px; width: 12px;
}}
QComboBox QAbstractItemView {{
    selection-background-color: {COLORS['accent_soft']};
    selection-color: {COLORS['accent']};
    background: {COLORS['surface']};
    border: 1px solid {COLORS['border_strong']};
    outline: none;
}}
QComboBox#manualCoordinateMode {{ min-width: 96px; }}
QComboBox[sensitivityControl="true"] {{ padding-left: 5px; font-size: 12px; }}
QDoubleSpinBox, QSpinBox {{ padding: 0 19px 0 6px; }}
QDoubleSpinBox[compactValueInput="true"] {{ padding: 0 14px 0 4px; font-size: 12px; }}
QDoubleSpinBox QLineEdit, QSpinBox QLineEdit, QComboBox QLineEdit {{
    min-height: 0; padding: 0; border: none; background: transparent;
}}
QLineEdit:hover, QComboBox:hover, QDoubleSpinBox:hover, QSpinBox:hover {{
    border-color: #7ba9ca;
}}
QLineEdit:focus, QComboBox:focus, QDoubleSpinBox:focus, QSpinBox:focus {{
    border-color: {COLORS['accent']};
    background: #f6fbff;
}}
QLineEdit:disabled, QComboBox:disabled, QDoubleSpinBox:disabled, QSpinBox:disabled {{
    color: {COLORS['disabled']};
    background: {COLORS['inactive']};
    border-color: {COLORS['border']};
}}
QComboBox#waypointStrategyCombo:disabled {{ color: {COLORS['muted']}; }}
QDoubleSpinBox::up-button, QDoubleSpinBox::down-button,
QSpinBox::up-button, QSpinBox::down-button {{
    subcontrol-origin: border;
    width: 17px;
    background: transparent;
    border: none;
}}
QDoubleSpinBox::up-button, QSpinBox::up-button {{
    subcontrol-position: top right; border-top-right-radius: {CONTROL_RADIUS}px;
}}
QDoubleSpinBox::down-button, QSpinBox::down-button {{
    subcontrol-position: bottom right; border-bottom-right-radius: {CONTROL_RADIUS}px;
}}
QDoubleSpinBox::up-button:hover, QDoubleSpinBox::down-button:hover,
QSpinBox::up-button:hover, QSpinBox::down-button:hover {{ background: {COLORS['accent_soft']}; }}
QDoubleSpinBox::up-button:pressed, QDoubleSpinBox::down-button:pressed,
QSpinBox::up-button:pressed, QSpinBox::down-button:pressed {{ background: #cbe5fa; }}
QDoubleSpinBox::up-arrow, QSpinBox::up-arrow {{
    image: url("{_SPIN_UP_ICON}"); width: 10px; height: 7px;
}}
QDoubleSpinBox::down-arrow, QSpinBox::down-arrow {{
    image: url("{_SPIN_DOWN_ICON}"); width: 10px; height: 7px;
}}
QCheckBox {{ spacing: 5px; }}
QCheckBox#logLevelDebug, QCheckBox#logLevelInfo,
QCheckBox#logLevelWarn, QCheckBox#logLevelError {{
    padding: 3px 6px;
    background: {COLORS['surface_alt']};
    border: 1px solid {COLORS['border']};
    border-radius: {CONTROL_RADIUS}px;
    font-family: "DejaVu Sans Mono", monospace;
    font-weight: 700;
}}
QCheckBox#logLevelDebug {{ color: {COLORS['muted']}; }}
QCheckBox#logLevelInfo {{ color: {COLORS['text']}; }}
QCheckBox#logLevelWarn {{ color: {COLORS['warning']}; }}
QCheckBox#logLevelError {{ color: {COLORS['danger']}; }}
QTableWidget, QTextEdit {{
    background: white;
    alternate-background-color: {COLORS['surface_alt']};
    border: 1px solid {COLORS['border']};
    border-radius: {SMALL_RADIUS}px;
    gridline-color: #e2e6ea;
    selection-background-color: #dcebf5;
    selection-color: {COLORS['text']};
}}
QHeaderView::section {{
    background: {COLORS['surface_alt']};
    border: none;
    border-right: 1px solid {COLORS['border']};
    border-bottom: 1px solid {COLORS['border_strong']};
    padding: 7px;
    font-weight: 700;
}}
QTableWidget#waypointTable QHeaderView::section,
QTableWidget#routeTagTable QHeaderView::section,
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
    min-height: {FIELD_HEIGHT}px;
    max-height: {FIELD_HEIGHT}px;
    padding: 0 13px;
    margin-right: 3px;
    background: transparent;
    color: {COLORS['muted']};
    border: 1px solid transparent;
    border-radius: {CONTROL_RADIUS}px;
}}
QTabBar::tab:hover {{ background: {COLORS['accent_soft']}; }}
QTabBar::tab:selected {{
    background: {COLORS['surface']};
    border-color: {COLORS['border']};
    color: {COLORS['accent']};
    font-weight: 700;
}}
QTabBar::tab:disabled {{ color: {COLORS['disabled']}; }}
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
    border-bottom-left-radius: {WINDOW_RADIUS - 1}px;
    border-bottom-right-radius: {WINDOW_RADIUS - 1}px;
}}
QToolTip {{ background: #243342; color: white; border: none; padding: 5px; }}
"""


for tone, colors in ACTIVITY_COLORS.items():
    STYLE_SHEET += f"""
QLabel#readiness[tone="{tone}"] {{ color: {colors.text}; }}
QFrame#activityBanner[displayTone="{tone}"] {{ background: {colors.background}; }}
"""

for mode, theme in ENVIRONMENT_THEMES.items():
    STYLE_SHEET += f"""
QMenuBar[environment="{mode}"], QFrame#windowControlStrip[environment="{mode}"] {{
    background: {theme.header};
    border-color: {theme.accent};
}}
QMenuBar[environment="{mode}"]::item:selected,
QWidget#windowControlStrip QPushButton[environment="{mode}"]:enabled:!checked:!pressed:hover {{
    color: {theme.accent};
    background: {theme.hover};
}}
QWidget#windowControlStrip QPushButton[environment="{mode}"]:focus {{
    border-color: {theme.accent};
}}
QLabel#environmentChip[environment="{mode}"],
QWidget#windowControlStrip QPushButton[environment="{mode}"]:enabled:checked,
QWidget#windowControlStrip QPushButton[environment="{mode}"]:enabled:pressed {{
    color: white;
    background: {theme.accent};
    border-color: {theme.accent};
}}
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
