#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""capture とプロファイルから SIP4D-ZIP を組み立てる。

ROS には一切依存しない。同じ capture から何度でも実行できる。
"""
import os

from . import payload as payload_mod
from .builder import Sip4dZipBuilder, jst_string
from .capture import CaptureReader


class PackError(ValueError):
    pass


class PackResult(object):
    def __init__(self, path, feature_num, skipped_no_position, max_segments):
        self.path = path
        self.feature_num = feature_num
        self.skipped_no_position = skipped_no_position
        self.max_segments = max_segments


def _position(profile, record):
    """プロファイルの geometry 指定に従って [経度, 緯度] を決める。

    from_record で測位できていないレコードは None を返して捨てる。
    既定座標で埋めると実在しない地点のデータを配信することになるため。
    """
    if profile.geometry == "fixed":
        return profile.fixed_point
    if record.has_position():
        return [record.lon, record.lat]
    return None


def pack(capture_dir, profile, output_path=None, output_dir="."):
    reader = CaptureReader(capture_dir)
    records = list(reader.records())
    if not records:
        raise PackError("capture にレコードが 1 件も無い: %s" % capture_dir)

    embedding = profile.payload.kind == "embed_base64"
    usable = []
    skipped = 0
    for record in records:
        position = _position(profile, record)
        if position is None:
            skipped += 1
            continue
        usable.append((record, position))
    if not usable:
        raise PackError(
            "位置が決まるレコードが 1 件も無い (%d 件を測位なしで除外)" % skipped
        )

    # 列は最大の分割数にそろえる。足りないぶんは空文字で埋める。
    max_segments = 0
    if embedding:
        for record, _ in usable:
            for rel in record.files:
                max_segments = max(
                    max_segments,
                    payload_mod.segments_needed(
                        reader.file_size(rel), profile.payload.stride
                    ),
                )

    columns = list(profile.columns)
    if max_segments:
        columns += payload_mod.binary_columns(max_segments)

    builder = Sip4dZipBuilder(
        title=profile.title,
        note=profile.note,
        provider_code=profile.provider_code,
        code=profile.code,
        category=profile.category,
        tags=profile.tags,
        ttid=profile.ttid,
        train_flag=profile.train_flag,
        author_name=profile.author.get("name", ""),
        author_email=profile.author.get("e-mail", ""),
        maintainer_name=profile.maintainer.get("name"),
        maintainer_email=profile.maintainer.get("e-mail"),
        disaster_name=profile.disaster_name,
        openflg=profile.openflg,
        testflg=profile.testflg,
        license_id=profile.license_id,
        license_note=profile.license_note,
        credit=profile.credit,
        remark=profile.remark,
        lgcode=profile.lgcode,
        columns_version=profile.columns_version,
        # 観測データなので information_date は最後のレコードの時刻
        information_date=max(r.t for r, _ in usable),
    )
    layer = builder.new_layer(
        profile.entry_title, columns, updated=max(r.t for r, _ in usable)
    )

    icon_classes = []
    for record, position in usable:
        props = dict(record.attrs)
        if profile.timestamp_column:
            props.setdefault(profile.timestamp_column, jst_string(record.t))
        if record.files:
            rel = record.files[0]
            if embedding:
                props.update(
                    payload_mod.binary_properties(
                        None,
                        data=reader.read_file(rel),
                        name=os.path.basename(rel),
                        stride=profile.payload.stride,
                        data_schema=profile.payload.data_schema,
                    )
                )
            elif profile.payload.kind == "icon":
                name = os.path.basename(rel)
                builder.add_icon(name, reader.read_file(rel))
                icon_classes.append(
                    {
                        "title": jst_string(record.t),
                        "value": name,
                        "point_type": "icon",
                        "icon": name,
                        "size": profile.payload.icon_size,
                    }
                )
        layer.add_point(position[0], position[1], props)

    if icon_classes:
        column = profile.column_names()[0]
        layer.style = {
            "num_class": len(icon_classes),
            "type": "point",
            "column": column,
            "classes": icon_classes,
        }

    if output_path is None:
        output_path = os.path.join(output_dir, builder.default_zip_name())
    builder.build(output_path)
    return PackResult(output_path, len(usable), skipped, max_segments)
