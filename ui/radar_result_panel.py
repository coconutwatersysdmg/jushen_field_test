"""Read-only radar output cards using the surrounding HMI's table layout."""
from __future__ import annotations
import json
from collections.abc import Mapping
from PySide6.QtCore import Qt
from PySide6.QtWidgets import (QAbstractItemView, QFrame, QHeaderView, QLabel, QScrollArea,
    QTableWidget, QTableWidgetItem, QToolButton, QTreeWidget, QTreeWidgetItem, QHBoxLayout, QVBoxLayout, QWidget)
from services.vehicle_attribute_display import vehicle_attribute_rows


class RadarResultPanel(QScrollArea):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWidgetResizable(True)
        self.setMinimumWidth(340)
        self.setFrameShape(QFrame.Shape.NoFrame)
        body = QWidget(); self.layout = QVBoxLayout(body)
        self.layout.setContentsMargins(4, 0, 0, 0); self.layout.setSpacing(7)
        self.setWidget(body)
        self.status = QLabel('选择PCD后，点击「开始雷达处理」')
        self.status.setWordWrap(True); self.status.setObjectName('successInfo')
        self.layout.addWidget(self.status)
        self.summary = self._table_card('雷达识别结果', ['字段', '值'])
        self.metrics = self._table_card('车板尺寸 / 姿态', ['数据', '单板/高板', '低板'])
        self.corners = self._table_card('全部角点 WORLD（mm）', ['角点', 'X', 'Y', 'Z'])
        self.counts = self._table_card('点数 / 各阶段耗时', ['字段', '值'])
        self.paths = self._table_card('输入 / 结果文件', ['字段', '值'])
        self.tree = QTreeWidget(); self.tree.setHeaderLabels(['完整输出字段', '值'])
        self.tree.setMinimumHeight(260); self.tree.setAlternatingRowColors(True)
        self.tree.itemExpanded.connect(self._expand_tree)
        self._card('完整输出 / 全部诊断信息', self.tree, False)
        self.layout.addStretch(1)
        self.set_result({})

    def _card(self, title, content, expanded=True):
        frame = QFrame(); frame.setObjectName('card')
        layout = QVBoxLayout(frame); layout.setContentsMargins(8, 6, 8, 8); layout.setSpacing(5)
        button = QToolButton(); button.setCheckable(True); button.setChecked(expanded)
        button.setArrowType(Qt.ArrowType.DownArrow if expanded else Qt.ArrowType.RightArrow)
        header=QHBoxLayout(); header.setSpacing(4)
        title_label=QLabel(title); title_label.setObjectName('sectionTitle')
        title_label.setCursor(Qt.CursorShape.PointingHandCursor)
        title_label.mousePressEvent=lambda event: button.setChecked(not button.isChecked())
        header.addWidget(button); header.addWidget(title_label,1)
        def toggle(value):
            content.setVisible(value)
            button.setArrowType(Qt.ArrowType.DownArrow if value else Qt.ArrowType.RightArrow)
        button.toggled.connect(toggle)
        content.setVisible(expanded)
        layout.addLayout(header); layout.addWidget(content)
        self.layout.addWidget(frame)

    def _table_card(self, title, columns):
        table = QTableWidget(0, len(columns)); table.setHorizontalHeaderLabels(columns)
        table.verticalHeader().setVisible(False); table.setAlternatingRowColors(True)
        table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        table.setWordWrap(True); table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        table.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self._card(title, table)
        return table

    @staticmethod
    def _fill(table, rows):
        table.setRowCount(len(rows))
        for i, row in enumerate(rows):
            for j, value in enumerate(row):
                item = QTableWidgetItem('—' if value is None else str(value))
                item.setToolTip(item.text())
                table.setItem(i, j, item)
        table.resizeRowsToContents()
        table.setFixedHeight(max(65, table.horizontalHeader().height()+sum(table.rowHeight(i) for i in range(len(rows)))+4))

    def set_status(self, text):
        self.status.setText(text)

    def set_result(self, result):
        self.result = dict(result or {})
        if result:
            self.status.setText(str(result.get('message') or ('处理完成' if result.get('success') else '处理未完成')))
            self.status.setStyleSheet('color: #b3261e;' if result.get('success') is False else '')
        rows = vehicle_attribute_rows(result)
        runtime = result.get('model_runtime') or {}
        device = runtime.get('gpu_name') or runtime.get('device') or ((result.get('timing') or {}).get('pointnet') or {}).get('device')
        if device:
            rows += [('运算设备', device), ('模型状态', '常驻复用' if runtime.get('resident') else '已加载')]
        rows += [('几何状态', result.get('geometry_status') or ('已完成' if result.get('success') else '待处理')),
                 ('有效角点', len(result.get('corner_ids') or [])),
                 ('坐标系 / 单位', f"{result.get('coordinate_frame', '—')} / {result.get('coordinate_unit', '—')}")]
        self._fill(self.summary, rows)
        boards = {b.get('board_label'): b for b in result.get('boards', [])}
        metric_rows = []
        for key, title, suffix in [('length_mm','长度','mm'),('width_mm','宽度','mm'),
                ('height_mean_mm','高度','mm'),('tilt_angle_deg','纵向倾角','°'),('offset_angle_deg','水平偏角','°')]:
            values = []
            for label in ('label_2', 'label_3'):
                value = boards.get(label, {}).get(key)
                values.append('—' if value is None else f'{value} {suffix}')
            metric_rows.append((title, *values))
        self._fill(self.metrics, metric_rows)
        points = result.get('world_points') or {}
        self._fill(self.corners, [(name, *[points[name].get(k) for k in ('x','y','z')])
                  for name in result.get('corner_ids', []) if name in points])
        stage_names = dict(original='原始点数', roi='ROI范围内', downsampled='体素处理后',
                           plane_filtered='去地面后', cluster_filtered='整车提取后', stat_filtered='离群点过滤后')
        count_rows = [(stage_names.get(str(key), str(key)), f'{value:,} 点' if isinstance(value,int) else value)
                      for key, value in (result.get('stage_counts') or {}).items()]
        count_rows += [(f'标签 {key}', f'{value:,} 点') for key, value in (result.get('dense_label_counts') or {}).items()]
        timing = result.get('timing') or {}
        for key, title in [('preprocess','预处理'),('pointnet','模型'),('truck_rotation_s','坐标修正'),('geometry_s','几何 / 结构判断'),('total_s','总耗时')]:
            value = timing.get(key)
            if isinstance(value, Mapping):
                value = value.get('inference_s', value.get('preprocess_total_s', value.get('total_s')))
            if isinstance(value, (int, float)):
                count_rows.append((title, f'{value:.3f} s'))
        self._fill(self.counts, count_rows or [('点数 / 耗时', '待处理')])
        path_keys = [('pcd_path','输入PCD'),('checkpoint_path','模型'),('result_json_path','角点JSON'),('segmented_cloud_path','全量分割TXT'),('result_dir','结果目录')]
        self._fill(self.paths, [(title, result.get(key) or '—') for key, title in path_keys])
        self.tree.clear()
        for key, value in result.items():
            self._add_item(self.tree, str(key), value)

    def _add_item(self, parent, key, value):
        item = QTreeWidgetItem(parent, [key, ''])
        if isinstance(value, (Mapping, list, tuple)):
            item.setText(1, f'{len(value)} 项')
            item.setData(0, Qt.ItemDataRole.UserRole, value)
            if value:
                QTreeWidgetItem(item, ['展开查看', ''])
        else:
            item.setText(1, json.dumps(value, ensure_ascii=False) if not isinstance(value, str) else value)
            item.setToolTip(1, item.text(1))

    def _expand_tree(self, item):
        value = item.data(0, Qt.ItemDataRole.UserRole)
        if value is None:
            return
        item.takeChildren(); item.setData(0, Qt.ItemDataRole.UserRole, None)
        iterator = value.items() if isinstance(value, Mapping) else enumerate(value)
        for key, child in iterator:
            self._add_item(item, str(key), child)
