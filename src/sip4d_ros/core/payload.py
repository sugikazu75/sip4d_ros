#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""任意のファイルを地物の属性として運ぶための符号化と復元。

規格は ZIP 内に 5 種類のファイルしか定義していないので、画像や CSV などの
実体は base64 にして属性値 (4000 文字以内) に分割して埋める。
imu_data_embed.py が実運用で使ってきた data_type / seg_num /
encoded_data_segN と同じ形式を踏襲する。
"""
import base64
import math
import mimetypes
import os

from .builder import Column, MAX_VALUE_LEN

# imu_data_embed.py と揃えた既定の分割幅
DEFAULT_SEGMENT_STRIDE = 2000
SEGMENT_PREFIX = "encoded_data_seg"


def split_base64(payload, stride=DEFAULT_SEGMENT_STRIDE):
    """bytes を base64 化し stride 文字ごとに分割したリストを返す。"""
    encoded = base64.b64encode(payload).decode("ascii")
    if stride > MAX_VALUE_LEN:
        raise ValueError("stride は %d 以下でなければならない" % MAX_VALUE_LEN)
    return [encoded[i : i + stride] for i in range(0, len(encoded), stride)]


def join_base64(properties, prefix=SEGMENT_PREFIX, seg_num_key="seg_num"):
    """split_base64 で埋め込んだ属性から元の bytes を復元する。"""
    seg_num = int(properties[seg_num_key])
    encoded = "".join(properties["%s%d" % (prefix, i)] for i in range(seg_num))
    return base64.b64decode(encoded)


def binary_columns(seg_num, prefix=SEGMENT_PREFIX, show_segments=False):
    """base64 分割属性に対応する属性定義 (表3) を作る。"""
    cols = [
        Column("data_name", "データ名", "埋め込みデータの元ファイル名"),
        Column("data_type", "データ種別", "埋め込みデータの MIME タイプ"),
        Column(
            "data_schema",
            "データ形式",
            "埋め込みデータの論理型名。意味はメタデータの note を参照",
        ),
        Column(
            "data_size", "データサイズ", "埋め込みデータの元のバイト数", type_="Integer"
        ),
        Column("seg_num", "分割数", "base64 分割数", type_="Integer"),
    ]
    for i in range(seg_num):
        cols.append(
            Column(
                "%s%d" % (prefix, i),
                "分割データ%d" % i,
                "base64 エンコードデータの第 %d 断片" % i,
                show=show_segments,
            )
        )
    return cols


def binary_properties(
    path,
    stride=DEFAULT_SEGMENT_STRIDE,
    prefix=SEGMENT_PREFIX,
    data=None,
    name=None,
    mime=None,
    data_schema="",
):
    """ファイルを base64 分割して属性辞書にする (imu_data_embed.py と同形式)。"""
    if data is None:
        with open(path, "rb") as fp:
            data = fp.read()
    name = name or os.path.basename(path)
    if mime is None:
        mime = mimetypes.guess_type(name)[0] or "application/octet-stream"
    segments = split_base64(data, stride)
    props = {
        "data_name": name,
        "data_type": mime,
        "data_schema": data_schema,
        "data_size": len(data),
        "seg_num": len(segments),
    }
    for i, seg in enumerate(segments):
        props["%s%d" % (prefix, i)] = seg
    return props


def segments_needed(byte_size, stride=DEFAULT_SEGMENT_STRIDE):
    """base64 化したときに必要な分割数を見積もる。"""
    return int(math.ceil(math.ceil(byte_size / 3.0) * 4 / float(stride)))


def decode_feature(properties, prefix=SEGMENT_PREFIX):
    """埋め込まれたファイルを復元する。

    戻り値: (保存すべきファイル名, MIME, data_schema, bytes)
    ファイル名は必ず basename に落とす。data_name に "../" が入っていても
    展開先の外に書き出さないため。
    """
    if "seg_num" not in properties:
        return None
    seg_num = int(properties["seg_num"])
    encoded = "".join(properties["%s%d" % (prefix, i)] for i in range(seg_num))
    data = base64.b64decode(encoded)
    declared = properties.get("data_size")
    if declared not in (None, "") and int(declared) != len(data):
        raise ValueError(
            "data_size が %s なのに復元結果は %d バイト" % (declared, len(data))
        )
    name = os.path.basename(str(properties.get("data_name") or "payload.bin"))
    if not name or name in (".", ".."):
        name = "payload.bin"
    return name, properties.get("data_type"), properties.get("data_schema"), data
