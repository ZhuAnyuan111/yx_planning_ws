import sys
from pathlib import Path

from .config import get_last_root, set_last_root
from .core import output_base_dir, scan_root, slice_synced_episode, sync_episode, validate_required_root
from .hdf5_export import export_synced_episode_to_hdf5


SLICE_LABEL_OPTIONS = [
    ("01_完整挖掘-卸载", "1. 完整挖掘-卸载（挖掘>提升>卸载>复位）"),
    ("02_挖掘等待", "2. 挖掘等待（挖掘>提升>等待）"),
    ("03_卸载复位", "3. 卸载复位（卸载>复位）"),
    ("04_单挖掘", "4. 挖掘单动作"),
    ("05_单提升", "5. 提升单动作"),
    ("06_单卸载", "6. 卸载单动作"),
    ("07_单复位", "7. 复位单动作"),
    ("08_单抹平", "8. 抹平单动作"),
    ("09_单清台", "9. 清台单动作"),
    ("10_单等待", "10. 等待单动作"),
]


def _require_qt():
    try:
        from PySide6.QtCore import Qt, QThread, QTimer, Signal
        from PySide6.QtGui import QColor, QPainter, QPen, QPixmap
        from PySide6.QtWidgets import (
            QApplication,
            QComboBox,
            QFileDialog,
            QGridLayout,
            QHBoxLayout,
            QLabel,
            QLineEdit,
            QListWidget,
            QListWidgetItem,
            QMainWindow,
            QMessageBox,
            QProgressBar,
            QPushButton,
            QSlider,
            QVBoxLayout,
            QWidget,
        )
    except Exception as exc:
        raise RuntimeError("PySide6 is required for the desktop app. Install PySide6 first.") from exc
    return locals()


qt = _require_qt()
QApplication = qt["QApplication"]
QColor = qt["QColor"]
QComboBox = qt["QComboBox"]
QFileDialog = qt["QFileDialog"]
QGridLayout = qt["QGridLayout"]
QHBoxLayout = qt["QHBoxLayout"]
QLabel = qt["QLabel"]
QLineEdit = qt["QLineEdit"]
QListWidget = qt["QListWidget"]
QListWidgetItem = qt["QListWidgetItem"]
QMainWindow = qt["QMainWindow"]
QMessageBox = qt["QMessageBox"]
QPainter = qt["QPainter"]
QPen = qt["QPen"]
QPixmap = qt["QPixmap"]
QProgressBar = qt["QProgressBar"]
QPushButton = qt["QPushButton"]
QSlider = qt["QSlider"]
QThread = qt["QThread"]
Signal = qt["Signal"]
QTimer = qt["QTimer"]
QVBoxLayout = qt["QVBoxLayout"]
QWidget = qt["QWidget"]
Qt = qt["Qt"]


class TimelineSlider(QSlider):
    def __init__(self, orientation, parent=None):
        super().__init__(orientation, parent)
        self.slice_start = None
        self.slice_end = None
        self.saved_ranges = []
        self.non_slice_ranges = []
        self.setMinimumHeight(42)

    def set_slice_markers(self, start, end):
        self.slice_start = start
        self.slice_end = end
        self.update()

    def set_saved_ranges(self, ranges):
        self.saved_ranges = list(ranges)
        self.update()

    def set_non_slice_ranges(self, ranges):
        self.non_slice_ranges = list(ranges)
        self.update()

    def _x_for_value(self, value):
        minimum = self.minimum()
        maximum = self.maximum()
        left = 14
        right = self.width() - 14
        if maximum <= minimum:
            return left
        ratio = float(value - minimum) / float(maximum - minimum)
        return int(left + ratio * (right - left))

    def paintEvent(self, event):
        super().paintEvent(event)
        if not self.isEnabled():
            return
        painter = QPainter(self)
        y = self.height() // 2
        bar_h = 7

        for start, end in self.non_slice_ranges:
            x1 = self._x_for_value(min(start, end))
            x2 = self._x_for_value(max(start, end))
            painter.fillRect(x1, y - bar_h // 2, max(3, x2 - x1 + 2), bar_h, QColor(70, 70, 70, 190))

        for start, end, kind in self.saved_ranges:
            x1 = self._x_for_value(min(start, end))
            x2 = self._x_for_value(max(start, end))
            color = QColor(76, 175, 80, 150) if kind == "dir" else QColor(255, 152, 0, 160)
            painter.fillRect(x1, y - bar_h - 7, max(2, x2 - x1), bar_h, color)

        if self.slice_start is not None and self.slice_end is not None:
            sx = self._x_for_value(min(self.slice_start, self.slice_end))
            ex = self._x_for_value(max(self.slice_start, self.slice_end))
            painter.fillRect(sx, y + 7, max(2, ex - sx), bar_h, QColor(33, 150, 243, 120))

        markers = [(self.slice_start, "S", QColor(33, 150, 243)), (self.slice_end, "E", QColor(244, 67, 54))]
        for value, label, color in markers:
            if value is None:
                continue
            x = self._x_for_value(value)
            painter.setPen(QPen(color, 2))
            painter.drawLine(x, 4, x, self.height() - 4)
            painter.drawText(x - 5, 12, label)
        painter.end()


class SyncWorker(QThread):
    progress = Signal(int, int, str)
    done = Signal(object)
    failed = Signal(str)

    def __init__(self, root_dir, episode_id, output_root=None, parent=None):
        super().__init__(parent)
        self.root_dir = Path(root_dir)
        self.episode_id = episode_id
        self.output_root = Path(output_root) if output_root is not None else None

    def run(self):
        try:
            result = sync_episode(
                self.root_dir,
                self.episode_id,
                output_root=self.output_root,
                progress_callback=lambda done, total, message: self.progress.emit(done, total, message),
            )
            self.done.emit(result)
        except Exception as exc:
            self.failed.emit(str(exc))


class ScanWorker(QThread):
    progress = Signal(int, int, str)
    done = Signal(object)
    failed = Signal(str)

    def __init__(self, root_dir, parent=None):
        super().__init__(parent)
        self.root_dir = Path(root_dir)

    def run(self):
        try:
            scans = scan_root(
                self.root_dir,
                progress_callback=lambda done, total, message: self.progress.emit(done, total, message),
            )
            self.done.emit(scans)
        except Exception as exc:
            self.failed.emit(str(exc))


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("NAS Data Sync Cutter")
        self.resize(1280, 820)
        self.root_dir = None
        self.scans = []
        self.current_episode = None
        self.current_scan = None
        self.current_root_dir = None
        self.current_processed_dir = None
        self.slice_start = None
        self.slice_end = None
        self.saved_ranges = []
        self.non_slice_fault_frames = []
        self.non_slice_fault_by_index = {}
        self.scan_worker = None
        self.sync_worker = None
        self.play_timer = QTimer(self)
        self.play_timer.timeout.connect(self.next_frame)

        self.root_edit = QLineEdit()
        self.root_edit.setReadOnly(True)
        choose_btn = QPushButton("选择数据目录")
        choose_btn.clicked.connect(self.choose_root)
        self.scan_btn = QPushButton("扫描")
        self.scan_btn.clicked.connect(self.scan)

        top = QHBoxLayout()
        top.addWidget(self.root_edit, 1)
        top.addWidget(choose_btn)
        top.addWidget(self.scan_btn)

        self.episode_list = QListWidget()
        self.episode_list.currentItemChanged.connect(self.on_episode_selected)

        self.image_labels = {}
        grid = QGridLayout()
        for idx, name in enumerate(["camera0", "camera1", "gray", "range"]):
            label = QLabel(name)
            label.setAlignment(Qt.AlignCenter)
            label.setMinimumSize(320, 220)
            label.setStyleSheet("background:#171717;color:#ddd;border:1px solid #444;")
            self.image_labels[name] = label
            grid.addWidget(label, idx // 2, idx % 2)

        self.info_label = QLabel("请选择数据目录")
        self.timeline_legend = QLabel("时间轴：蓝色=当前切片，深灰色=不可切片故障帧，绿色=已保存目录切片，橙色=已保存HDF5")
        self.label_combo = QComboBox()
        for prefix, text in SLICE_LABEL_OPTIONS:
            self.label_combo.addItem(text, prefix)
        label_row = QHBoxLayout()
        label_row.addWidget(QLabel("标签"))
        label_row.addWidget(self.label_combo, 1)

        self.progress_bar = QProgressBar()
        self.progress_bar.setRange(0, 100)
        self.progress_bar.setValue(0)
        self.progress_bar.setTextVisible(True)
        self.progress_bar.hide()
        self.slider = TimelineSlider(Qt.Horizontal)
        self.slider.setEnabled(False)
        self.slider.valueChanged.connect(self.show_frame)

        self.sync_btn = QPushButton("同步当前片段")
        self.sync_btn.clicked.connect(self.sync_current)
        play_btn = QPushButton("播放/暂停")
        play_btn.clicked.connect(self.toggle_play)
        prev_btn = QPushButton("上一帧")
        prev_btn.clicked.connect(self.prev_frame)
        next_btn = QPushButton("下一帧")
        next_btn.clicked.connect(self.next_frame)
        set_start_btn = QPushButton("设为开始")
        set_start_btn.clicked.connect(self.set_slice_start)
        set_end_btn = QPushButton("设为结束")
        set_end_btn.clicked.connect(self.set_slice_end)
        save_dir_btn = QPushButton("保存目录切片")
        save_dir_btn.clicked.connect(self.save_slice_dir)
        save_hdf5_btn = QPushButton("保存HDF5")
        save_hdf5_btn.clicked.connect(self.save_slice_hdf5)

        controls = QHBoxLayout()
        for button in [self.sync_btn, play_btn, prev_btn, next_btn, set_start_btn, set_end_btn, save_dir_btn, save_hdf5_btn]:
            controls.addWidget(button)

        right = QVBoxLayout()
        right.addLayout(grid, 1)
        right.addWidget(self.info_label)
        right.addWidget(self.progress_bar)
        right.addWidget(self.timeline_legend)
        right.addLayout(label_row)
        right.addWidget(self.slider)
        right.addLayout(controls)

        body = QHBoxLayout()
        body.addWidget(self.episode_list, 0)
        body.addLayout(right, 1)

        root = QVBoxLayout()
        root.addLayout(top)
        root.addLayout(body, 1)
        widget = QWidget()
        widget.setLayout(root)
        self.setCentralWidget(widget)

        last_root = get_last_root()
        if last_root and last_root.exists():
            self.load_root(last_root, remember=False)

    def choose_root(self):
        folder = QFileDialog.getExistingDirectory(self, "选择数据根目录")
        if folder:
            self.load_root(Path(folder))

    def load_root(self, root, remember=True):
        ok, missing = validate_required_root(root)
        if not ok:
            QMessageBox.warning(self, "目录无效", "缺少目录: %s" % ", ".join(missing))
            return
        self.root_dir = Path(root)
        self.root_edit.setText(str(root))
        if remember:
            set_last_root(root)
        self.scan()

    def scan(self):
        if not self.root_dir:
            return
        if self.scan_worker and self.scan_worker.isRunning():
            return
        self.scan_btn.setEnabled(False)
        self.sync_btn.setEnabled(False)
        self.slider.setEnabled(False)
        self.progress_bar.show()
        self.progress_bar.setValue(0)
        self.progress_bar.setFormat("准备扫描...")
        self.info_label.setText("正在扫描并检测大JSON，请稍候")
        self.scan_worker = ScanWorker(self.root_dir, self)
        self.scan_worker.progress.connect(self.on_scan_progress)
        self.scan_worker.done.connect(self.on_scan_done)
        self.scan_worker.failed.connect(self.on_scan_failed)
        self.scan_worker.start()

    def on_scan_progress(self, done, total, message):
        total = max(1, total)
        value = int(done * 100 / total)
        self.progress_bar.setValue(value)
        self.progress_bar.setFormat("%s%%  %s" % (value, message))
        self.info_label.setText(message)

    def on_scan_done(self, scans):
        self.scans = list(scans)
        self.episode_list.clear()
        for scan in self.scans:
            status = "可同步" if scan.syncable else ("结构完整/不可同步" if scan.complete else "缺少数据")
            if scan.is_split_chunk:
                status = "%s/拆分片段" % status
            item = QListWidgetItem("%s  |  %s  |  JSON重叠帧:%d" % (scan.episode_id, status, scan.json_frames_in_overlap))
            item.setData(Qt.UserRole, scan)
            self.episode_list.addItem(item)
        self.current_scan = None
        self.current_episode = None
        self.current_root_dir = None
        self.current_processed_dir = None
        self.slice_start = None
        self.slice_end = None
        self.saved_ranges = []
        self.non_slice_fault_frames = []
        self.non_slice_fault_by_index = {}
        self.slider.setEnabled(False)
        self.slider.set_saved_ranges([])
        self.slider.set_non_slice_ranges([])
        self.slider.set_slice_markers(None, None)
        self.progress_bar.setValue(100)
        self.progress_bar.setFormat("扫描完成")
        self.scan_btn.setEnabled(True)
        self.sync_btn.setEnabled(True)
        self.info_label.setText("扫描完成，共 %d 个片段" % len(self.scans))

    def on_scan_failed(self, message):
        self.scan_btn.setEnabled(True)
        self.sync_btn.setEnabled(True)
        self.progress_bar.hide()
        QMessageBox.critical(self, "扫描失败", message)

    def _scan_for_current(self):
        if self.current_scan:
            return self.current_scan
        for scan in self.scans:
            if scan.episode_id == self.current_episode:
                return scan
        return None

    def on_episode_selected(self, current, previous):
        if not current:
            return
        scan = current.data(Qt.UserRole)
        self.current_scan = scan
        self.current_episode = scan.episode_id
        self.current_root_dir = Path(scan.root_dir or self.root_dir)
        scan = self._scan_for_current()
        if scan:
            split_text = " | 来源:%s" % scan.source_episode_id if scan.is_split_chunk else ""
            self.info_label.setText(
                "片段 %s%s | complete=%s syncable=%s | overlap=%s-%s | %s"
                % (
                    scan.episode_id,
                    split_text,
                    scan.complete,
                    scan.syncable,
                    scan.overlap_start_ms,
                    scan.overlap_end_ms,
                    scan.reason,
                )
            )
        self.current_processed_dir = None
        self.slice_start = None
        self.slice_end = None
        self.saved_ranges = []
        self.non_slice_fault_frames = []
        self.non_slice_fault_by_index = {}
        self.slider.setEnabled(False)
        self.slider.set_saved_ranges([])
        self.slider.set_non_slice_ranges([])
        self.slider.set_slice_markers(None, None)

    def sync_current(self):
        if not self.root_dir or not self.current_root_dir or not self.current_episode:
            return
        if self.sync_worker and self.sync_worker.isRunning():
            return
        self.sync_btn.setEnabled(False)
        self.slider.setEnabled(False)
        self.non_slice_fault_frames = []
        self.non_slice_fault_by_index = {}
        self.slider.set_non_slice_ranges([])
        self.progress_bar.show()
        self.progress_bar.setValue(0)
        self.progress_bar.setFormat("准备同步...")
        self.info_label.setText("正在同步片段 %s，请稍候" % self.current_episode)
        self.sync_worker = SyncWorker(
            self.current_root_dir,
            self.current_episode,
            output_base_dir(self.root_dir) / "processed",
            self,
        )
        self.sync_worker.progress.connect(self.on_sync_progress)
        self.sync_worker.done.connect(self.on_sync_done)
        self.sync_worker.failed.connect(self.on_sync_failed)
        self.sync_worker.start()

    def on_sync_progress(self, done, total, message):
        total = max(1, total)
        value = int(done * 100 / total)
        self.progress_bar.setValue(value)
        self.progress_bar.setFormat("%s%%  %s" % (value, message))
        self.info_label.setText(message)

    def _non_slice_index_ranges(self):
        indexes = sorted(self.non_slice_fault_by_index)
        if not indexes:
            return []
        ranges = []
        start = indexes[0]
        end = indexes[0]
        for index in indexes[1:]:
            if index == end + 1:
                end = index
                continue
            ranges.append((start, end))
            start = index
            end = index
        ranges.append((start, end))
        return ranges

    def _first_sliceable_range(self, frame_count):
        start = None
        for index in range(frame_count):
            if index in self.non_slice_fault_by_index:
                if start is not None:
                    return start, index - 1
                continue
            if start is None:
                start = index
        if start is not None:
            return start, frame_count - 1
        return None, None

    def _non_slice_marks_in_index_range(self, start_idx, end_idx):
        return [
            self.non_slice_fault_by_index[index]
            for index in range(start_idx, end_idx + 1)
            if index in self.non_slice_fault_by_index
        ]

    def _format_non_slice_fault_message(self, marks):
        samples = ", ".join("%s(%s)" % (mark.timestamp_ms, mark.fault_code) for mark in marks[:5])
        if len(marks) > 5:
            samples = "%s, ..." % samples
        return "所选切片包含 %d 个不可切片故障帧：%s" % (len(marks), samples)

    def _reject_non_slice_current_frame(self):
        mark = self.non_slice_fault_by_index.get(self.slider.value())
        if not mark:
            return False
        self.info_label.setText("当前帧不可切片：%s(%s)" % (mark.timestamp_ms, mark.fault_code))
        return True

    def on_sync_done(self, result):
        self.current_processed_dir = result.output_dir
        self.slider.setEnabled(True)
        self.slider.setMinimum(0)
        self.slider.setMaximum(max(0, result.frame_count - 1))
        self.non_slice_fault_frames = list(result.non_slice_fault_frames)
        self.non_slice_fault_by_index = {mark.index: mark for mark in self.non_slice_fault_frames}
        self.slice_start, self.slice_end = self._first_sliceable_range(result.frame_count)
        self.saved_ranges = []
        self.slider.set_saved_ranges([])
        self.slider.set_non_slice_ranges(self._non_slice_index_ranges())
        self.slider.set_slice_markers(self.slice_start, self.slice_end)
        self.progress_bar.setValue(100)
        self.progress_bar.setFormat("同步完成")
        self.sync_btn.setEnabled(True)
        fault_text = ""
        if self.non_slice_fault_frames:
            fault_text = "，不可切片故障帧 %d 个" % len(self.non_slice_fault_frames)
        if self.slice_start is None or self.slice_end is None:
            fault_text = "%s，未找到可切片范围" % fault_text
        self.info_label.setText("同步完成: %s 帧%s，输出 %s" % (result.frame_count, fault_text, result.output_dir))
        self.show_frame()

    def on_sync_failed(self, message):
        self.sync_btn.setEnabled(True)
        self.progress_bar.hide()
        QMessageBox.critical(self, "同步失败", message)

    def _frame_files(self):
        if not self.current_processed_dir or not self.current_episode:
            return {}
        base = Path(self.current_processed_dir)

        def by_stem(path):
            try:
                return int(path.stem)
            except Exception:
                return path.name

        return {
            "camera0": sorted((base / "camera_data" / ("%s_camera_0" % self.current_episode)).glob("*"), key=by_stem),
            "camera1": sorted((base / "camera_data" / ("%s_camera_1" % self.current_episode)).glob("*"), key=by_stem),
            "gray": sorted((base / "grayPicture" / ("%s_graypic" % self.current_episode)).glob("*"), key=by_stem),
            "range": sorted((base / "rangePicture" / ("%s_rangepic" % self.current_episode)).glob("*"), key=by_stem),
        }

    def show_frame(self):
        files = self._frame_files()
        idx = self.slider.value()
        for name, items in files.items():
            if idx >= len(items):
                continue
            pixmap = QPixmap(str(items[idx]))
            if not pixmap.isNull():
                self.image_labels[name].setPixmap(pixmap.scaled(self.image_labels[name].size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def toggle_play(self):
        if self.play_timer.isActive():
            self.play_timer.stop()
        else:
            self.play_timer.start(100)

    def next_frame(self):
        if not self.slider.isEnabled():
            return
        value = self.slider.value() + 1
        if value > self.slider.maximum():
            value = self.slider.minimum()
        self.slider.setValue(value)

    def prev_frame(self):
        if not self.slider.isEnabled():
            return
        value = self.slider.value() - 1
        if value < self.slider.minimum():
            value = self.slider.maximum()
        self.slider.setValue(value)

    def set_slice_start(self):
        if self._reject_non_slice_current_frame():
            return
        self.slice_start = self.slider.value()
        self.slider.set_slice_markers(self.slice_start, self.slice_end)
        self.info_label.setText("切片开始帧: %d" % self.slice_start)

    def set_slice_end(self):
        if self._reject_non_slice_current_frame():
            return
        self.slice_end = self.slider.value()
        self.slider.set_slice_markers(self.slice_start, self.slice_end)
        self.info_label.setText("切片结束帧: %d" % self.slice_end)

    def _slice_ms_range(self):
        files = self._frame_files().get("gray", [])
        if not files:
            raise ValueError("请先同步片段")
        if self.slice_start is None or self.slice_end is None:
            raise ValueError("请先设置有效切片起止帧")
        start_idx = min(self.slice_start, self.slice_end)
        end_idx = max(self.slice_start, self.slice_end)
        marks = self._non_slice_marks_in_index_range(start_idx, end_idx)
        if marks:
            raise ValueError(self._format_non_slice_fault_message(marks))
        return int(files[start_idx].stem), int(files[end_idx].stem), start_idx, end_idx

    def _selected_label(self):
        index = self.label_combo.currentIndex()
        if index < 0:
            raise ValueError("请先选择标签")
        return str(self.label_combo.currentData()), self.label_combo.currentText()

    def _mark_saved_range(self, start_idx, end_idx, kind):
        self.saved_ranges.append((start_idx, end_idx, kind))
        self.slider.set_saved_ranges(self.saved_ranges)

    def save_slice_dir(self):
        try:
            label_prefix, label_text = self._selected_label()
            start_ms, end_ms, start_idx, end_idx = self._slice_ms_range()
            out = slice_synced_episode(
                self.current_processed_dir,
                self.current_episode,
                start_ms,
                end_ms,
                output_base_dir(self.root_dir) / "slices",
                name_prefix=label_prefix,
            )
            self._mark_saved_range(start_idx, end_idx, "dir")
            self.info_label.setText("目录切片已保存: %s | %s" % (label_text, out))
        except Exception as exc:
            QMessageBox.critical(self, "保存失败", str(exc))

    def save_slice_hdf5(self):
        try:
            label_prefix, label_text = self._selected_label()
            start_ms, end_ms, start_idx, end_idx = self._slice_ms_range()
            out = slice_synced_episode(
                self.current_processed_dir,
                self.current_episode,
                start_ms,
                end_ms,
                output_base_dir(self.root_dir) / "slices",
                name_prefix=label_prefix,
            )
            hdf5_path = output_base_dir(self.root_dir) / "hdf5_dataset" / (
                "%s_episode_%s_%d_%d.hdf5" % (label_prefix, self.current_episode, start_ms, end_ms)
            )
            _, warnings = export_synced_episode_to_hdf5(out, self.current_episode, hdf5_path)
            self._mark_saved_range(start_idx, end_idx, "hdf5")
            warning_text = "; ".join(warnings) if warnings else "无附加警告"
            self.info_label.setText("HDF5已保存: %s | %s | %s" % (label_text, hdf5_path, warning_text))
        except Exception as exc:
            QMessageBox.critical(self, "HDF5失败", str(exc))


def main():
    app = QApplication(sys.argv)
    win = MainWindow()
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
