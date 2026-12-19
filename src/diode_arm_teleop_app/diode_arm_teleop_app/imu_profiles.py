"""Atomic, bounded calibration history; contains no ROS or motion commands."""
from copy import deepcopy
from datetime import datetime, timezone
import fcntl
import json
import math
import os
from pathlib import Path
import tempfile
import uuid

from .imu_calibration import quaternion


class CalibrationProfiles:
    LIMIT = 3
    MAX_BYTES = 65536

    def __init__(self, path=None):
        # None is an in-memory store for isolated tests, never the ROS default.
        self.path = Path(path).expanduser() if path is not None else None
        self.data = self._empty()
        self.error = None
        self._refresh()

    @staticmethod
    def _empty():
        return dict(version=1, selected_hand='right', defaults=dict(right=None, left=None),
                    records=dict(right=[], left=[]))

    def _validate(self, data):
        if not isinstance(data, dict) or data.get('version') != 1:
            raise ValueError('标定文件格式或版本不支持，原文件没有被覆盖。')
        if data.get('selected_hand') not in ('right', 'left'):
            raise ValueError('标定文件的左右手记录无效，原文件没有被覆盖。')
        seen = set()
        for hand in ('right', 'left'):
            rows = data.get('records', {}).get(hand)
            if not isinstance(rows, list) or len(rows) > self.LIMIT:
                raise ValueError('标定文件记录数量无效，原文件没有被覆盖。')
            for row in rows:
                if not isinstance(row, dict) or row.get('hand') != hand:
                    raise ValueError('标定文件中的记录无效，原文件没有被覆盖。')
                key = row.get('id')
                if not isinstance(key, str) or len(key) != 32 or key in seen:
                    raise ValueError('标定文件的记录编号无效，原文件没有被覆盖。')
                try:
                    uuid.UUID(hex=key)
                    datetime.fromisoformat(row['created_at'])
                except (ValueError, KeyError, TypeError, AttributeError) as exc:
                    raise ValueError('标定文件的编号或日期无效，原文件没有被覆盖。') from exc
                seen.add(key)
                if not isinstance(row.get('name'), str) or not 1 <= len(row['name']) <= 40:
                    raise ValueError('标定文件的名称无效，原文件没有被覆盖。')
                row['mapping'] = quaternion(row.get('mapping'))
                row['reference_map'] = quaternion(row.get('reference_map'))
                metrics = row.get('metrics')
                if not isinstance(metrics, dict) or set(metrics) != {'front_degrees', 'down_degrees', 'axis_separation_degrees'}:
                    raise ValueError('标定文件的动作数据无效，原文件没有被覆盖。')
                if any(isinstance(v, bool) or not isinstance(v, (int, float)) or
                       not math.isfinite(v) or not 0 <= v <= 180 for v in metrics.values()):
                    raise ValueError('标定文件的角度无效，原文件没有被覆盖。')
            chosen = data.get('defaults', {}).get(hand)
            if chosen is not None and chosen not in {row['id'] for row in rows}:
                raise ValueError('标定文件的默认方案不存在，原文件没有被覆盖。')
        return data

    def _read(self):
        if self.path is None:
            return deepcopy(self.data)
        try:
            with self.path.open('rb') as stream:
                raw = stream.read(self.MAX_BYTES+1)
        except FileNotFoundError:
            return self._empty()
        if len(raw) > self.MAX_BYTES:
            raise ValueError('标定文件过大，原文件没有被覆盖。')
        try:
            return self._validate(json.loads(raw))
        except (UnicodeError, json.JSONDecodeError, TypeError, AttributeError) as exc:
            raise ValueError('标定文件损坏，原文件没有被覆盖；请检查文件后重试。') from exc

    def _refresh(self):
        try:
            self.data, self.error = self._read(), None
        except (OSError, ValueError) as exc:
            self.error = str(exc)

    def _write(self, data):
        body = json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2)+'\n'
        fd, temporary = tempfile.mkstemp(prefix='.imu-', suffix='.tmp', dir=self.path.parent)
        try:
            with os.fdopen(fd, 'w', encoding='utf-8') as stream:
                stream.write(body)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, self.path)
        finally:
            if os.path.exists(temporary):
                os.unlink(temporary)

    def _change(self, fn):
        try:
            if self.path is None:
                data = deepcopy(self.data)
                result = fn(data)
                self._validate(data)
            else:
                self.path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
                fd = os.open(str(self.path)+'.lock', os.O_CREAT | os.O_RDWR, 0o600)
                with os.fdopen(fd, 'a') as lock:
                    fcntl.flock(lock, fcntl.LOCK_EX)
                    data = self._read()  # Merge against the latest file under the writer lock.
                    result = fn(data)
                    self._validate(data)
                    self._write(data)
            self.data, self.error = data, None
            return deepcopy(result)
        except OSError as exc:
            raise ValueError('无法保存标定文件，请检查目录和写入权限；原有记录未修改，也没有自动采用本次结果。可选择“仅本次使用”。') from exc

    def save(self, hand, mapping, reference_map, metrics, name=''):
        if hand not in ('right', 'left') or not isinstance(name, str) or len(name.strip()) > 40:
            raise ValueError('请选择左右手，方案名称最多 40 个字。')
        created = datetime.now(timezone.utc).isoformat(timespec='seconds')
        label = '右手' if hand == 'right' else '左手'
        row = dict(id=uuid.uuid4().hex, hand=hand, name=name.strip() or label+'标定',
                   created_at=created, mapping=quaternion(mapping),
                   reference_map=quaternion(reference_map), metrics=deepcopy(metrics))
        def add(data):
            data['records'][hand] = [row]+data['records'][hand][:self.LIMIT-1]
            data['defaults'][hand] = row['id']
            data['selected_hand'] = hand
            return row
        return self._change(add)

    def get(self, profile_id):
        if not isinstance(profile_id, str):
            raise ValueError('请选择一套已保存的标定。')
        self._refresh()
        if self.error:
            raise ValueError('无法读取已保存的标定：'+self.error)
        for rows in self.data['records'].values():
            for row in rows:
                if row['id'] == profile_id:
                    return deepcopy(row)
        raise ValueError('这套标定已不存在，可能已被更新的记录淘汰。请刷新列表后重新选择。')

    def select(self, profile_id):
        def choose(data):
            for hand, rows in data['records'].items():
                for row in rows:
                    if row['id'] == profile_id:
                        data['defaults'][hand] = profile_id
                        data['selected_hand'] = hand
                        return row
            raise ValueError('这套标定已不存在，请刷新列表后重新选择。')
        return self._change(choose)

    def default(self):
        self._refresh()
        if self.error:
            return None
        hand = self.data['selected_hand']
        chosen = self.data['defaults'][hand]
        return next((deepcopy(row) for row in self.data['records'][hand] if row['id'] == chosen), None)

    def status(self):
        self._refresh()
        return dict(records={hand: [{k: row[k] for k in ('id', 'hand', 'name', 'created_at')}
                                    for row in self.data['records'][hand]] for hand in ('right', 'left')},
                    defaults=deepcopy(self.data['defaults']), selected_hand=self.data['selected_hand'],
                    limit=self.LIMIT, file_path=str(self.path) if self.path else None, error=self.error)
