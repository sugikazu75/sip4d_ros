#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""collect と pack の間の中間形式 (capture) の読み書き。

capture を挟むことで ROS 依存が収集段だけに閉じる。同じ capture から何度でも
pack し直せるので、プロファイルを直すたびに bag を再生する必要が無い。

    capture_20260821_211500/
    |-- capture.json     収集元・件数などの素性
    |-- records.jsonl    1 行 1 レコード
    `-- files/           base64 で埋め込む実体
"""
import json
import os

from .record import Record

CAPTURE_JSON = "capture.json"
RECORDS_JSONL = "records.jsonl"
FILES_DIR = "files"


def _safe_relpath(name):
    """capture の外を指す相対パスを弾く。"""
    normalized = os.path.normpath(name).replace(os.sep, "/")
    if normalized.startswith("/") or normalized.startswith(".."):
        raise ValueError("capture の外を指すパスは扱えない: %r" % name)
    return normalized


class CaptureWriter(object):
    """収集器が使う書き出し側。

    with 文で使うと close() が呼ばれ capture.json が書かれる。
    """

    def __init__(self, directory, task, source=None):
        self.directory = directory
        self.task = task
        self.source = dict(source or {})
        self.files_dir = os.path.join(directory, FILES_DIR)
        os.makedirs(self.files_dir, exist_ok=True)
        self._records_path = os.path.join(directory, RECORDS_JSONL)
        self._fp = open(self._records_path, "w", encoding="utf-8")
        self._count = 0
        self._first_t = None
        self._last_t = None

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()
        return False

    def add_file(self, name, data):
        """バイナリを files/ に置き、レコードに書く相対パスを返す。"""
        safe = os.path.basename(name)
        if not safe or safe in (".", ".."):
            raise ValueError("ファイル名が不正: %r" % name)
        with open(os.path.join(self.files_dir, safe), "wb") as fp:
            fp.write(data)
        return "%s/%s" % (FILES_DIR, safe)

    def append(self, record):
        for rel in record.files:
            path = os.path.join(self.directory, _safe_relpath(rel))
            if not os.path.exists(path):
                raise ValueError("レコードが参照するファイルが無い: %r" % rel)
        self._fp.write(json.dumps(record.to_dict(), ensure_ascii=False) + "\n")
        self._count += 1
        if self._first_t is None or record.t < self._first_t:
            self._first_t = record.t
        if self._last_t is None or record.t > self._last_t:
            self._last_t = record.t

    def close(self):
        if self._fp.closed:
            return
        self._fp.close()
        meta = {
            "task": self.task,
            "record_num": self._count,
            "started": self._first_t,
            "ended": self._last_t,
            "source": self.source,
        }
        with open(
            os.path.join(self.directory, CAPTURE_JSON), "w", encoding="utf-8"
        ) as fp:
            json.dump(meta, fp, ensure_ascii=False, indent=2)


class CaptureReader(object):
    """pack が使う読み出し側。"""

    def __init__(self, directory):
        if not os.path.isdir(directory):
            raise ValueError("capture ディレクトリが無い: %r" % directory)
        self.directory = directory
        meta_path = os.path.join(directory, CAPTURE_JSON)
        if not os.path.exists(meta_path):
            raise ValueError("%s が無い: %r" % (CAPTURE_JSON, directory))
        with open(meta_path, encoding="utf-8") as fp:
            self.meta = json.load(fp)
        self.task = self.meta.get("task")

    def records(self):
        path = os.path.join(self.directory, RECORDS_JSONL)
        if not os.path.exists(path):
            raise ValueError("%s が無い: %r" % (RECORDS_JSONL, self.directory))
        with open(path, encoding="utf-8") as fp:
            for lineno, line in enumerate(fp, start=1):
                line = line.strip()
                if not line:
                    continue
                try:
                    yield Record.from_dict(json.loads(line))
                except ValueError as exc:
                    raise ValueError("%s の %d 行目: %s" % (RECORDS_JSONL, lineno, exc))

    def read_file(self, rel):
        with open(os.path.join(self.directory, _safe_relpath(rel)), "rb") as fp:
            return fp.read()

    def file_size(self, rel):
        return os.path.getsize(os.path.join(self.directory, _safe_relpath(rel)))
