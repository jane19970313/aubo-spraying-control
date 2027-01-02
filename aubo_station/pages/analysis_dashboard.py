"""Static, lightweight Analysis dashboard and history dialogs."""

from pathlib import Path
from datetime import datetime
import math

from ..config import (
    ACTIVE_ROBOTS, LOG_DIRECTORY, ROBOT_STATUS_COLORS, ROBOT_STATUS_TEXTS,
    ROBOT_STATUS_SLOW_BLINK_HZ, ROBOT_STATUS_FAST_BLINK_HZ,
    AUBO_JOINT_LIMIT_WARNING_MARGIN_DEG, AUBO_JOINT_LIMIT_DANGER_MARGIN_DEG,
    AUBO_JOINT_TEMPERATURE_WARNING_C, AUBO_JOINT_TEMPERATURE_DANGER_C,
)
from ..services.log_manager import read_production_sessions

from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QColor, QPixmap
from PySide6.QtSvg import QSvgRenderer
from PySide6.QtWidgets import (
    QDialog, QFrame, QGridLayout, QHBoxLayout, QHeaderView, QLabel,
    QPushButton, QProgressBar, QTabWidget, QTableWidget,
    QTableWidgetItem, QVBoxLayout, QWidget,
)


COLORS = {
    "background": "#0B1118",
    "panel": "#07121A",
    "panel_alt": "#0C202A",
    "border": "#24404C",
    "text": "#E5F0F4",
    "muted": "#91A9B5",
    "cyan": "#16C7D9",
    "green": "#20C878",
    "yellow": "#E0AD35",
    "red": "#E04452",
}


def _robot_svg():
    return b"""<svg xmlns="http://www.w3.org/2000/svg" width="220" height="260" viewBox="0 0 220 260">
      <defs>
        <linearGradient id="metal" x1="0" y1="0" x2="1" y2="1">
          <stop offset="0" stop-color="#DDE8EC"/><stop offset=".35" stop-color="#8299A5"/>
          <stop offset=".7" stop-color="#405967"/><stop offset="1" stop-color="#B6C7CD"/>
        </linearGradient>
        <linearGradient id="dark" x1="0" y1="0" x2="1" y2="1">
          <stop offset="0" stop-color="#53717F"/><stop offset="1" stop-color="#172B36"/>
        </linearGradient>
      </defs>
      <ellipse cx="112" cy="238" rx="73" ry="10" fill="#02070B" opacity=".7"/>
      <path d="M58 211h105l13 20H45Z" fill="url(#dark)" stroke="#78909B" stroke-width="2"/>
      <path d="M75 210v-29h70v29Z" fill="url(#metal)" stroke="#D2E0E5" stroke-width="2"/>
      <path d="M85 181 79 154l23-13 28 12-7 28Z" fill="url(#dark)" stroke="#AFC1C8" stroke-width="2"/>
      <circle cx="111" cy="151" r="19" fill="#1A303B" stroke="#AFC1C8" stroke-width="5"/>
      <circle cx="111" cy="151" r="7" fill="#16C7D9"/>
      <path d="m96 137-26-38 17-13 37 37-4 20Z" fill="url(#metal)" stroke="#C5D5DB" stroke-width="2"/>
      <path d="m70 99-17-30 17-14 26 32-7 19Z" fill="url(#dark)" stroke="#AFC1C8" stroke-width="2"/>
      <circle cx="61" cy="65" r="16" fill="#1B303A" stroke="#AFC1C8" stroke-width="5"/>
      <circle cx="61" cy="65" r="6" fill="#16C7D9"/>
      <path d="m57 52-21-24 13-13 28 22-3 21Z" fill="url(#metal)" stroke="#C5D5DB" stroke-width="2"/>
      <circle cx="43" cy="25" r="12" fill="#203945" stroke="#AFC1C8" stroke-width="4"/>
      <path d="m39 14-10-8 7-5 15 9Z" fill="#DDE8EC"/>
      <path d="M32 5 23 1M38 11 31 2" stroke="#DDE8EC" stroke-width="3" stroke-linecap="round"/>
      <path d="M81 157 98 166M125 139l12-7" stroke="#DDE8EC" stroke-width="3" opacity=".7"/>
    </svg>"""


def _panel(title, parent=None):
    frame = QFrame(parent)
    frame.setObjectName("AnalysisPanel")
    layout = QVBoxLayout(frame)
    layout.setContentsMargins(18, 15, 18, 16)
    layout.setSpacing(12)
    heading = QHBoxLayout()
    label = QLabel(title.upper())
    label.setObjectName("AnalysisSectionTitle")
    heading.addWidget(label)
    heading.addStretch(1)
    layout.addLayout(heading)
    return frame, layout


def _format_table(table):
    table.setAlternatingRowColors(True)
    table.setShowGrid(True)
    table.setGridStyle(Qt.PenStyle.SolidLine)
    table.setWordWrap(False)
    table.verticalHeader().setVisible(False)
    table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
    table.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
    table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
    table.verticalHeader().setDefaultSectionSize(46)
    table.horizontalHeader().setMinimumHeight(46)
    table.setStyleSheet(
        "QTableWidget { color:#D8E6EB; background:#07121A; alternate-background-color:#0C202A; "
        "border:1px solid #24404C; gridline-color:#24404C; font-size:16px; }"
        "QHeaderView::section { color:#83E9F4; background:#10232D; border:0; "
        "border-bottom:1px solid #31515E; padding:12px 10px; font-size:16px; font-weight:800; }"
        "QTableWidget::item { padding:10px; }"
        "QTableWidget::item:selected { background:#174454; color:#FFFFFF; }"
    )


def _fill_table(table, headers, rows):
    table.setColumnCount(len(headers))
    table.setHorizontalHeaderLabels(headers)
    table.setRowCount(len(rows))
    for row_index, row in enumerate(rows):
        for column_index, value in enumerate(row):
            item = QTableWidgetItem(str(value))
            if column_index == len(row) - 1:
                item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
            table.setItem(row_index, column_index, item)
    _format_table(table)


def _load_all_production_records():
    records = []
    if not LOG_DIRECTORY.is_dir():
        return records
    for day_directory in sorted(LOG_DIRECTORY.iterdir()):
        if not day_directory.is_dir():
            continue
        records.extend(read_production_sessions(day_directory.name))
    return sorted(records, key=lambda item: item.get("start_time", ""))


def _format_duration(seconds):
    if seconds is None:
        return "—"
    total = max(0, int(float(seconds)))
    hours, remainder = divmod(total, 3600)
    minutes, secs = divmod(remainder, 60)
    if hours:
        return f"{hours} h {minutes:02d} min"
    if minutes:
        return f"{minutes} min {secs:02d} sec"
    return f"{secs} sec"


class ProductionHistoryDialog(QDialog):
    """Production session history read from date-based JSONL records."""

    def __init__(self, records=None, parent=None):
        super().__init__(parent)
        self.setWindowTitle("PRODUCTION HISTORY")
        self.resize(1120, 760)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(22, 20, 22, 20)
        layout.setSpacing(16)

        title = QLabel("PRODUCTION HISTORY")
        title.setObjectName("AnalysisDialogTitle")
        layout.addWidget(title)

        records = list(records if records is not None else _load_all_production_records())
        tabs = QTabWidget()
        tabs.setObjectName("HistoryTabs")
        sessions = QTableWidget()
        session_rows = [
            (
                item.get("date", ""),
                item.get("start_time", ""),
                item.get("end_time", ""),
                item.get("entry_crossing_count", 0),
                item.get("fully_painted_count", 0),
                _format_duration(item.get("expected_runtime_sec")),
                _format_duration(item.get("actual_runtime_sec")),
            )
            for item in records
        ]
        _fill_table(
            sessions,
            ("Date", "Start", "End", "Entry", "Painted", "Expected", "Actual"),
            session_rows,
        )
        sessions.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
        tabs.addTab(sessions, "Sessions")

        daily_totals = {}
        for item in records:
            day = item.get("date", "")
            totals = daily_totals.setdefault(day, {"entry": 0, "painted": 0, "runtime": 0.0})
            totals["entry"] += int(item.get("entry_crossing_count") or 0)
            totals["painted"] += int(item.get("fully_painted_count") or 0)
            totals["runtime"] += float(item.get("actual_runtime_sec") or 0.0)
        daily_table = QTableWidget()
        daily_rows = [
            (day, values["entry"], values["painted"], _format_duration(values["runtime"]))
            for day, values in sorted(daily_totals.items())
        ]
        _fill_table(daily_table, ("Date", "Entry Crossings", "Fully Painted", "Actual Time"), daily_rows)
        tabs.addTab(daily_table, "Daily Totals")
        layout.addWidget(tabs, 1)
        footer = QHBoxLayout()
        note = QLabel(f"{len(records)} production session(s) loaded from daily logs")
        note.setObjectName("AnalysisMuted")
        footer.addWidget(note)
        footer.addStretch(1)
        close = QPushButton("CLOSE")
        close.setObjectName("AnalysisSecondaryButton")
        close.clicked.connect(self.accept)
        footer.addWidget(close)
        layout.addLayout(footer)
        self.setStyleSheet(_dialog_stylesheet())


class AlarmHistoryDialog(QDialog):
    """Full alarm/event history table."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("ALARM HISTORY")
        self.resize(1280, 760)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(22, 20, 22, 20)
        layout.setSpacing(16)

        title = QLabel("ALARM HISTORY")
        title.setObjectName("AnalysisDialogTitle")
        layout.addWidget(title)

        table = QTableWidget()
        _fill_table(
            table,
            ("Time", "Robot", "Joint", "Alarm Description", "Status", "Cleared At"),
            [],
        )
        table.horizontalHeader().setSectionResizeMode(3, QHeaderView.ResizeMode.Stretch)
        layout.addWidget(table, 1)

        footer = QHBoxLayout()
        note = QLabel("No recorded alarm events.")
        note.setObjectName("AnalysisMuted")
        footer.addWidget(note)
        footer.addStretch(1)
        close = QPushButton("CLOSE")
        close.setObjectName("AnalysisSecondaryButton")
        close.clicked.connect(self.accept)
        footer.addWidget(close)
        layout.addLayout(footer)
        self.setStyleSheet(_dialog_stylesheet())


def _dialog_stylesheet():
    return """
        QDialog { background:#0B1118; color:#E5F0F4; }
        QLabel#AnalysisDialogTitle { color:#55E6D2; font-size:28px; font-weight:900; letter-spacing:1px; }
        QLabel#AnalysisMuted { color:#8199A5; font-size:14px; }
        QTabWidget::pane { border:1px solid #24404C; background:#07121A; }
        QTabBar::tab { color:#AFC2CD; background:#10202A; padding:14px 24px; margin-right:4px; font-size:16px; font-weight:700; }
        QTabBar::tab:selected { color:#55E6D2; background:#173744; border-bottom:2px solid #16C7D9; }
        QPushButton#AnalysisSecondaryButton { color:#55E6D2; background:#10202A; border:1px solid #286071;
            border-radius:6px; padding:11px 28px; font-size:15px; font-weight:800; }
        QPushButton#AnalysisSecondaryButton:hover { background:#173744; }
    """


class RobotStatusCard(QFrame):
    """Original Analysis robot card layout, populated only with live AUBO telemetry."""

    def __init__(self, robot_number, parent=None):
        super().__init__(parent)
        self.robot_number = int(robot_number)
        self.joint_angle_labels = {}
        self.joint_temperature_labels = {}
        self.joint_bars = {}
        self.setObjectName("RobotStatusCard")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(16, 14, 16, 14)
        layout.setSpacing(11)

        header = QHBoxLayout()
        name = QLabel(f"ROBOT {self.robot_number}  ·  AUBO i5")
        name.setObjectName("RobotCardTitle")
        header.addWidget(name)
        header.addStretch(1)
        status_color = ROBOT_STATUS_COLORS["GRAY"]
        status_widget = QWidget()
        status_layout = QHBoxLayout(status_widget)
        status_layout.setContentsMargins(10, 6, 10, 6)
        status_layout.setSpacing(9)
        lamp = QLabel()
        lamp.setObjectName("RobotStatusLamp")
        lamp.setFixedSize(28, 28)
        lamp.setStyleSheet(
            f"background:qradialgradient(cx:0.34, cy:0.28, radius:1.0, fx:0.34, fy:0.28, stop:0 {status_color}, stop:0.18 {status_color}, stop:0.58 {status_color}, stop:0.86 #34424B, stop:1 #172832); border:0; border-radius:14px;"
        )
        status_layout.addWidget(lamp)
        self.status_lamp = lamp
        self.status_label = QLabel(ROBOT_STATUS_TEXTS["STATUS_UNKNOWN"].upper())
        self.status_label.setObjectName("RobotState")
        self.status_label.setStyleSheet(f"color:{status_color};")
        status_layout.addWidget(self.status_label)
        header.addWidget(status_widget)
        layout.addLayout(header)

        body = QHBoxLayout()
        body.setContentsMargins(0, 0, 0, 0)
        body.setSpacing(6)

        model = QLabel()
        model.setObjectName("RobotIllustration")
        model.setAlignment(Qt.AlignmentFlag.AlignCenter)
        model.setFixedWidth(150)
        model.setFixedHeight(260)
        model.setAlignment(Qt.AlignmentFlag.AlignHCenter | Qt.AlignmentFlag.AlignTop)
        image_path = Path(__file__).resolve().parent.parent / "assets" / "industrial_robot.svg"
        renderer = QSvgRenderer(str(image_path))
        image = QPixmap(150, 240)
        image.fill(Qt.GlobalColor.transparent)
        if renderer.isValid():
            from PySide6.QtGui import QPainter
            painter = QPainter(image)
            renderer.render(painter)
            painter.end()
            model.setPixmap(image)
        else:
            model.setText("ROBOT IMAGE\nNOT FOUND")
            model.setStyleSheet("color:#91A9B5; font-size:13px; font-weight:800;")
        body.addWidget(model)

        joint_panel = QWidget()
        joint_layout = QVBoxLayout(joint_panel)
        joint_layout.setContentsMargins(0, 0, 0, 0)
        joint_layout.setSpacing(4)

        column_header = QHBoxLayout()
        column_header.setSpacing(6)
        column_header.addSpacing(38)
        angle_header = QLabel("ANGLE")
        angle_header.setObjectName("JointColumnHeader")
        angle_header.setAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
        column_header.addWidget(angle_header, 1)
        temp_header = QLabel("TEMP")
        temp_header.setObjectName("JointColumnHeader")
        temp_header.setFixedWidth(72)
        temp_header.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        column_header.addWidget(temp_header)
        joint_layout.addLayout(column_header)

        for index in range(6):
            row = QHBoxLayout()
            row.setSpacing(6)
            joint_label = QLabel(f"J{index + 1}")
            joint_label.setObjectName("JointName")
            joint_label.setFixedWidth(38)
            row.addWidget(joint_label)

            angle_cell = QWidget()
            angle_layout = QHBoxLayout(angle_cell)
            angle_layout.setContentsMargins(0, 0, 0, 0)
            angle_layout.setSpacing(6)
            bar = QProgressBar()
            bar.setObjectName("JointRangeBar")
            bar.setRange(0, 100)
            bar.setValue(0)
            bar.setTextVisible(False)
            bar.setFixedHeight(21)
            bar.setMinimumWidth(120)
            bar.setStyleSheet(
                "QProgressBar { background:#172630; border:1px solid #304955; border-radius:4px; }"
                f"QProgressBar::chunk {{ background:{COLORS['cyan']}; border-radius:3px; }}"
            )
            angle_layout.addWidget(bar, 1)
            angle_label = QLabel("--")
            angle_label.setObjectName("JointAngle")
            angle_label.setMinimumWidth(70)
            angle_label.setAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
            angle_layout.addWidget(angle_label)
            row.addWidget(angle_cell, 1)

            temp_label = QLabel("--")
            temp_label.setObjectName("JointTemperature")
            temp_label.setStyleSheet(f"color:{COLORS['muted']}; font-weight:800;")
            temp_label.setFixedWidth(72)
            temp_label.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            row.addWidget(temp_label)
            joint_layout.addLayout(row)
            self.joint_bars[index] = bar
            self.joint_angle_labels[index] = angle_label
            self.joint_temperature_labels[index] = temp_label

        body.addWidget(joint_panel, 1)
        layout.addLayout(body, 1)

    def set_telemetry(self, snapshot):
        snapshot = snapshot if isinstance(snapshot, dict) else {}
        connected = bool(snapshot.get("connected", False))
        positions = snapshot.get("joint_positions")
        temperatures = snapshot.get("joint_temperatures")
        joint_min = snapshot.get("joint_min_positions")
        joint_max = snapshot.get("joint_max_positions")
        if not isinstance(positions, (list, tuple)) or len(positions) != 6:
            positions = None
        if not isinstance(temperatures, (list, tuple)) or len(temperatures) != 6:
            temperatures = None
        if not isinstance(joint_min, (list, tuple)) or len(joint_min) != 6:
            joint_min = None
        if not isinstance(joint_max, (list, tuple)) or len(joint_max) != 6:
            joint_max = None

        for index in range(6):
            angle = None
            try:
                if positions is not None:
                    angle = math.degrees(float(positions[index]))
                    if not math.isfinite(angle):
                        angle = None
            except (TypeError, ValueError, OverflowError):
                pass
            angle_label = self.joint_angle_labels[index]
            angle_label.setText(f"{angle:+.1f}°" if angle is not None else "--")
            if angle is not None and joint_min is not None and joint_max is not None:
                try:
                    minimum = math.degrees(float(joint_min[index]))
                    maximum = math.degrees(float(joint_max[index]))
                    if not math.isfinite(minimum) or not math.isfinite(maximum) or maximum <= minimum:
                        raise ValueError("Invalid live joint limit.")
                    bar_value = max(
                        0, min(100, round((angle - minimum) / (maximum - minimum) * 100.0))
                    )
                    limit_margin = min(angle - minimum, maximum - angle)
                    bar_color = (
                        COLORS["red"] if limit_margin <= AUBO_JOINT_LIMIT_DANGER_MARGIN_DEG
                        else COLORS["yellow"] if limit_margin <= AUBO_JOINT_LIMIT_WARNING_MARGIN_DEG
                        else COLORS["green"]
                    )
                    self.joint_bars[index].setValue(bar_value)
                    self.joint_bars[index].setStyleSheet(
                        "QProgressBar { background:#172630; border:1px solid #304955; border-radius:4px; }"
                        f"QProgressBar::chunk {{ background:{bar_color}; border-radius:3px; }}"
                    )
                    self.joint_bars[index].setToolTip(
                        f"ARCS limit: {minimum:+.1f}° to {maximum:+.1f}° | "
                        f"Remaining margin: {limit_margin:.1f}°"
                    )
                except (TypeError, ValueError, OverflowError):
                    self.joint_bars[index].setValue(0)
                    self.joint_bars[index].setToolTip("Live joint limits unavailable")
            else:
                self.joint_bars[index].setValue(0)
                self.joint_bars[index].setStyleSheet(
                    "QProgressBar { background:#172630; border:1px solid #304955; border-radius:4px; }"
                    f"QProgressBar::chunk {{ background:{COLORS['muted']}; border-radius:3px; }}"
                )
                self.joint_bars[index].setToolTip("Live joint limits unavailable")

            temperature = None
            try:
                if temperatures is not None:
                    temperature = float(temperatures[index])
                    if not math.isfinite(temperature):
                        temperature = None
            except (TypeError, ValueError, OverflowError):
                pass
            temp_label = self.joint_temperature_labels[index]
            temp_label.setText(f"{temperature:.1f}°C" if temperature is not None else "--")
            temp_color = (
                COLORS["red"] if temperature is not None and temperature >= AUBO_JOINT_TEMPERATURE_DANGER_C
                else COLORS["yellow"] if temperature is not None and temperature >= AUBO_JOINT_TEMPERATURE_WARNING_C
                else COLORS["green"] if temperature is not None
                else COLORS["muted"]
            )
            temp_label.setStyleSheet(f"color:{temp_color}; font-weight:800;")

class AnalysisDashboard(QWidget):
    """Analysis page matching the operator's three-robot / production / alarm sketch."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("AnalysisDashboard")
        self.robot_status_labels = {}
        self.robot_status_lamps = {}
        self.robot_status_timers = {}
        self.robot_status_phases = {}
        self.robot_status_colors = {}
        self.robot_cards = {}
        self.production_records = _load_all_production_records()
        today = datetime.now().astimezone().date().isoformat()
        today_records = [item for item in self.production_records if item.get("date") == today]
        today_entry = sum(int(item.get("entry_crossing_count") or 0) for item in today_records)
        today_painted = sum(int(item.get("fully_painted_count") or 0) for item in today_records)
        today_runtime = sum(float(item.get("actual_runtime_sec") or 0.0) for item in today_records)
        self.setStyleSheet("""
            QWidget#AnalysisDashboard { background:#0B1118; }
            QFrame#RobotStatusCard, QFrame#AnalysisPanel {
                background:#07121A; border:1px solid #31515E; border-radius:15px;
            }
            QLabel#RobotCardTitle { color:#F0F6FA; font-size:19px; font-weight:900; letter-spacing:1px; }
            QLabel#RobotState { color:#F0F6FA; background:transparent; border:0; padding:0; font-size:15px; font-weight:900; }
            QLabel#RobotIllustration { background:#091720; border:1px solid #203A46; border-radius:9px; }
            QLabel#JointColumnHeader { color:#9BB4C0; font-size:17px; font-weight:900; letter-spacing:.5px; }
            QLabel#JointName { color:#D7E5EA; font-size:16px; font-weight:900; }
            QLabel#JointAngle { color:#F0F7FA; font-size:19px; font-weight:900; font-family:monospace; }
            QLabel#JointTemperature { font-size:18px; font-weight:900; font-family:monospace; }
            QLabel#RobotStatusText { font-size:15px; font-weight:900; letter-spacing:1px; }
            QLabel#AnalysisSectionTitle { color:#C4F4F0; font-size:20px; font-weight:900; letter-spacing:1px; }
            QLabel#ProductionMetricLabel { color:#9FB6C9; font-size:15px; font-weight:700; }
            QLabel#ProductionMetricValue { color:#83E9F4; font-size:34px; font-weight:900; font-family:monospace; }
            QLabel#ProductionMetricUnit { color:#8199A5; font-size:13px; }
            QLabel#AlarmText { color:#D8E6EB; font-size:15px; font-weight:700; }
            QLabel#AlarmTime { color:#8199A5; font-size:13px; font-family:monospace; }
            QPushButton#AnalysisViewAll { color:#55E6D2; background:#0B1C26; border:1px solid #286071;
                border-radius:5px; padding:9px 17px; font-size:14px; font-weight:900; }
            QPushButton#AnalysisViewAll:hover { background:#173744; }
        """)

        root = QVBoxLayout(self)
        root.setContentsMargins(10, 9, 10, 10)
        root.setSpacing(9)

        top_row = QHBoxLayout()
        top_row.setSpacing(12)
        for robot_number in ACTIVE_ROBOTS:
            card = RobotStatusCard(robot_number)
            self.robot_cards[robot_number] = card
            self.robot_status_labels[robot_number] = card.status_label
            self.robot_status_lamps[robot_number] = card.status_lamp
            self.robot_status_colors[robot_number] = ROBOT_STATUS_COLORS["GRAY"]
            timer = QTimer(self)
            timer.timeout.connect(lambda number=robot_number: self._toggle_status_lamp(number))
            self.robot_status_timers[robot_number] = timer
            self.robot_status_phases[robot_number] = True
            top_row.addWidget(card, 1)
        root.addLayout(top_row, 3)

        bottom_row = QHBoxLayout()
        bottom_row.setSpacing(12)

        production_panel, production_layout = _panel("Production Summary")
        production_header = production_layout.itemAt(0).layout()
        view_production = QPushButton("VIEW ALL")
        view_production.setObjectName("AnalysisViewAll")
        view_production.clicked.connect(self._show_production_history)
        production_header.addWidget(view_production)

        metrics = QGridLayout()
        metrics.setHorizontalSpacing(22)
        metrics.setVerticalSpacing(12)
        self._add_metric(metrics, 0, 0, "TODAY'S ENTRY CROSSINGS", f"{today_entry:,}", "")
        self._add_metric(metrics, 0, 1, "TODAY'S FULLY PAINTED", f"{today_painted:,}", "")
        self._add_metric(metrics, 1, 0, "TODAY'S ACTUAL RUN TIME", _format_duration(today_runtime), "")
        self._add_metric(metrics, 1, 1, "TODAY'S RUN SESSIONS", str(len(today_records)), "")
        production_layout.addLayout(metrics, 1)
        bottom_row.addWidget(production_panel, 1)

        alarms_panel, alarms_layout = _panel("Recent Alarms")
        alarm_header = alarms_layout.itemAt(0).layout()
        view_alarms = QPushButton("VIEW ALL")
        view_alarms.setObjectName("AnalysisViewAll")
        view_alarms.clicked.connect(self._show_alarm_history)
        alarm_header.addWidget(view_alarms)

        no_alarm = QLabel("NO LIVE ALARM EVENTS")
        no_alarm.setObjectName("AnalysisMuted")
        no_alarm.setAlignment(Qt.AlignmentFlag.AlignCenter)
        alarms_layout.addWidget(no_alarm, 1)
        bottom_row.addWidget(alarms_panel, 1)
        root.addLayout(bottom_row, 2)

    def set_robot_status(self, robot, result):
        robot = int(robot)
        label = self.robot_status_labels.get(robot)
        lamp = self.robot_status_lamps.get(robot)
        timer = self.robot_status_timers.get(robot)
        if label is None or lamp is None or timer is None or not isinstance(result, dict):
            return

        color_key = str(result.get("color_key", "GRAY")).strip().upper()
        color = ROBOT_STATUS_COLORS.get(color_key, ROBOT_STATUS_COLORS["GRAY"])
        display_mode = str(result.get("display_mode", "slow_blink"))
        label.setText(str(result.get("text", ROBOT_STATUS_TEXTS["STATUS_UNKNOWN"])).upper())
        label.setStyleSheet(f"color:{color};")
        self.robot_status_colors[robot] = color

        timer.stop()
        self.robot_status_phases[robot] = True
        lamp.setStyleSheet(
            f"background:qradialgradient(cx:0.34, cy:0.28, radius:1.0, fx:0.34, fy:0.28, stop:0 {color}, stop:0.18 {color}, stop:0.58 {color}, stop:0.86 #34424B, stop:1 #172832); border:0; border-radius:14px;"
        )
        if display_mode == "slow_blink":
            hz = max(0.05, float(ROBOT_STATUS_SLOW_BLINK_HZ))
            timer.start(max(1, round(500.0 / hz)))
        elif display_mode == "fast_blink":
            hz = max(0.05, float(ROBOT_STATUS_FAST_BLINK_HZ))
            timer.start(max(1, round(500.0 / hz)))

    def _toggle_status_lamp(self, robot):
        robot = int(robot)
        lamp = self.robot_status_lamps.get(robot)
        if lamp is None:
            return
        visible = not self.robot_status_phases.get(robot, True)
        self.robot_status_phases[robot] = visible
        color = self.robot_status_colors.get(robot, ROBOT_STATUS_COLORS["GRAY"])
        fill = color if visible else "transparent"
        lamp.setStyleSheet(
            f"background:qradialgradient(cx:0.34, cy:0.28, radius:1.0, fx:0.34, fy:0.28, stop:0 {fill}, stop:0.18 {fill}, stop:0.58 {fill}, stop:0.86 #34424B, stop:1 #172832); border:0; border-radius:14px;"
        )

    def update_robot_telemetry(self, robot, snapshot):
        card = self.robot_cards.get(int(robot))
        if card is not None:
            card.set_telemetry(snapshot)

    @staticmethod
    def _add_metric(layout, row, column, caption, value, unit):
        cell = QWidget()
        cell_layout = QVBoxLayout(cell)
        cell_layout.setContentsMargins(0, 0, 0, 0)
        cell_layout.setSpacing(2)
        name = QLabel(caption)
        name.setObjectName("ProductionMetricLabel")
        number = QLabel(value)
        number.setObjectName("ProductionMetricValue")
        value_row = QHBoxLayout()
        value_row.setContentsMargins(0, 0, 0, 0)
        value_row.addWidget(number)
        if unit:
            unit_label = QLabel(unit)
            unit_label.setObjectName("ProductionMetricUnit")
            value_row.addWidget(unit_label, 0, Qt.AlignmentFlag.AlignBottom)
        value_row.addStretch(1)
        cell_layout.addWidget(name)
        cell_layout.addLayout(value_row)
        layout.addWidget(cell, row, column)

    def _show_production_history(self):
        ProductionHistoryDialog(self.production_records, self).exec()

    def _show_alarm_history(self):
        AlarmHistoryDialog(self).exec()
