#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""SIP4D-ZIP validator (JSA-S1016:2023 箇条6 準拠チェック)

使い方:
    python3 scripts/sip4d_zip_validator.py <file.zip | directory> [...]

ERROR   規格違反（SIP4D 側で取り込みエラーになりうる）
WARN    規格上は許容されるが推奨に反する / 相互運用上の問題
"""
import argparse
import json
import os
import re
import sys
import zipfile

# --- 規格が定める値の集合 -------------------------------------------------

SPEC_VERSION = "1.1"  # 表5 項番1: 本規格では"1.1"(文字列)とすること

CATEGORIES = [
    "気象",
    "地震",
    "津波",
    "土砂災害",
    "洪水",
    "火山",
    "人的被害",
    "建物被害",
    "公共施設",
    "交通",
    "ライフライン",
    "通信",
    "燃料・エネルギー",
    "SNS情報",
    "画像・動画",
    "避難",
    "物資",
    "医療",
    "廃棄物",
    "派遣",
    "本部設置",
    "法律適用",
    "その他",
]

LICENSE_IDS = ["cc-zero", "cc-by", "cc-by-sa", "cc-nc", "other-nc", "other-closed"]
LICENSE_NOTE_REQUIRED = ("other-nc", "other-closed")

TESTFLGS = ["通常", "訓練", "試験"]
PAYLOAD_TYPES = ["VECTOR", "RASTER", "BINARY"]

GEOMETRY_TYPES = [
    "Point",
    "MultiPoint",
    "LineString",
    "MultiLineString",
    "Polygon",
    "MultiPolygon",
]

COLUMN_TYPES = ["String", "Integer", "Double", "List", "Datetime"]

# 表1 SIP4D情報種別コード
SIP4D_CODES = {
    "01-001-01": ("避難所", "point"),
    "01-002-01": ("物資拠点", "point"),
    "01-003-01": ("有床病院", "point"),
    "01-004-01": ("災害廃棄物仮置き場", "point"),
    "01-005-01": ("道路規制", "point"),
    "01-005-02": ("道路規制", "line"),
    "01-006-01": ("給水拠点", "point"),
    "01-007-01": ("断水戸数", "point"),
    "01-008-03": ("浸水域", "polygon"),
    "01-009-01": ("河川決壊箇所", "point"),
    "01-009-02": ("河川決壊箇所", "line"),
    "01-009-03": ("河川決壊箇所", "polygon"),
    "01-010-01": ("土砂災害発生場所", "point"),
    "01-010-02": ("土砂災害発生場所", "line"),
    "01-010-03": ("土砂災害発生場所", "polygon"),
    "01-011-01": ("地域別被害数", "point"),
    "01-012-01": ("地域別罹災証明発行件数", "point"),
    "99-999-99": ("その他(ユニバーサルモデル)", None),
}

GEOM_FAMILY = {
    "Point": "point",
    "MultiPoint": "point",
    "LineString": "line",
    "MultiLineString": "line",
    "Polygon": "polygon",
    "MultiPolygon": "polygon",
}

# 6.7 c) 各要素の値の文字数は 4000 文字を上限とする
MAX_VALUE_LEN = 4000
# 6.4 e) [任意の属性名]は100文字以内の英数小文字及び"_"
ATTR_NAME_RE = re.compile(r"^[a-z0-9_]{1,100}$")
# 6.8 b) 8-4-4-4-12 の16進数
TTID_RE = re.compile(
    r"^[0-9a-fA-F]{8}-[0-9a-fA-F]{4}-[0-9a-fA-F]{4}-" r"[0-9a-fA-F]{4}-[0-9a-fA-F]{12}$"
)
# YYYY-MM-DDThh:mm:ss (日本標準時)
DATETIME_RE = re.compile(r"^\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}$")
DATETIME_ISH_RE = re.compile(r"^\d{4}-\d{2}-\d{2}[T ]\d{2}:\d{2}")
# 6.2 [訓練フラグ]は英数小文字
TRAINFLAG_RE = re.compile(r"^[a-z0-9]+$")
META_NAME = "sip4d_zip_meta.json"


class Report(object):
    def __init__(self, target):
        self.target = target
        self.errors = []
        self.warns = []

    def error(self, where, msg):
        self.errors.append((where, msg))

    def warn(self, where, msg):
        self.warns.append((where, msg))

    def dump(self):
        print("=" * 78)
        print("SIP4D-ZIP validation: %s" % self.target)
        print("=" * 78)
        for where, msg in self.errors:
            print("  [ERROR] %-34s %s" % (where, msg))
        for where, msg in self.warns:
            print("  [WARN ] %-34s %s" % (where, msg))
        print("-" * 78)
        print(
            "  ERROR: %d / WARN: %d -> %s"
            % (len(self.errors), len(self.warns), "NG" if self.errors else "OK")
        )
        print()
        return not self.errors


# --- 入力の読み出し -------------------------------------------------------


def load_members(target):
    """zip / ディレクトリを {相対パス: bytes} に正規化して返す。"""
    members = {}
    if os.path.isdir(target):
        for root, _dirs, files in os.walk(target):
            for name in files:
                path = os.path.join(root, name)
                rel = os.path.relpath(path, target).replace(os.sep, "/")
                with open(path, "rb") as fp:
                    members[rel] = fp.read()
        return members
    with zipfile.ZipFile(target) as zf:
        for info in zf.infolist():
            if info.is_dir():
                continue
            members[info.filename] = zf.read(info)
    return members


def parse_json(rep, path, raw):
    """UTF-8/BOM を検査したうえで JSON をパースする。失敗時は None。"""
    if raw.startswith(b"\xef\xbb\xbf"):
        rep.error(path, "BOM 付き UTF-8。規格は BOM なし UTF-8 を要求 (表5 項番24)")
        raw = raw[3:]
    try:
        text = raw.decode("utf-8")
    except UnicodeDecodeError as exc:
        rep.error(path, "UTF-8 として復号できない: %s" % exc)
        return None
    try:
        return json.loads(text)
    except ValueError as exc:
        rep.error(path, "JSON として解析できない: %s" % exc)
        return None


# --- 6.2 命名規約 ---------------------------------------------------------


def split_sip4d_name(stem):
    """[訓練フラグ_]提供元コード_情報種別コード_YYYYMMDDhhmmss_連番 を分解する。

    情報種別コードはハイフン区切りなので、後ろから固定長で取る。
    戻り値: (trainflag, provider, code, datetime14, seq) / 不一致なら None
    """
    parts = stem.split("_")
    if len(parts) not in (4, 5):
        return None
    if not re.match(r"^\d{14}$", parts[-2]) or not re.match(r"^\d+$", parts[-1]):
        return None
    if len(parts) == 5:
        return parts[0], parts[1], parts[2], parts[-2], parts[-1]
    return None, parts[0], parts[1], parts[-2], parts[-1]


def check_naming(rep, members):
    """地理空間データファイル名の規約を検査し、prefix -> 情報を返す。"""
    geojsons = {}
    for path in members:
        if not path.endswith(".geojson"):
            continue
        where = path
        if "/" in path:
            rep.error(
                where,
                "6.2 の命名規約はフラットなファイル名を前提とする。"
                "ZIP 直下に置くこと（サブディレクトリ不可）",
            )
        base = os.path.basename(path)
        stem = base[: -len(".geojson")]
        parsed = split_sip4d_name(stem)
        if parsed is None:
            rep.error(
                where,
                "6.2 ①違反。'[訓練フラグ_]提供元コード_情報種別コード_"
                "YYYYMMDDhhmmss_連番.geojson' でなければならない",
            )
            geojsons[path] = None
            continue
        trainflag, provider, code, dt14, seq = parsed
        if trainflag is not None and not TRAINFLAG_RE.match(trainflag):
            rep.error(where, "[訓練フラグ] は英数小文字のみ: %r" % trainflag)
        if not check_dt14(dt14):
            rep.error(where, "[YYYYMMDDhhmmss] が日時として不正: %r" % dt14)
        if seq.lstrip("0") == "" or int(seq) < 1:
            rep.error(where, "[連番] は 1 から始まる整数: %r" % seq)
        columns_path = os.path.join(
            os.path.dirname(path), stem + "_columns.json"
        ).replace(os.sep, "/")
        if columns_path not in members:
            rep.error(
                where,
                "対になる属性定義ファイル %s が無い (6.2 ②/6.5 必須)"
                % os.path.basename(columns_path),
            )
            columns_path = None
        style_path = os.path.join(os.path.dirname(path), stem + "_style.json").replace(
            os.sep, "/"
        )
        geojsons[path] = {
            "stem": stem,
            "provider": provider,
            "code": code,
            "dt14": dt14,
            "seq": seq,
            "trainflag": trainflag,
            "columns": columns_path,
            "style": style_path if style_path in members else None,
        }
    if not geojsons:
        rep.error(
            "(zip)", "地理空間データファイル(*.geojson)が 1 つも無い (6.5 a) 必須)"
        )
    return geojsons


def check_dt14(dt14):
    try:
        y, mo, d = int(dt14[0:4]), int(dt14[4:6]), int(dt14[6:8])
        h, mi, s = int(dt14[8:10]), int(dt14[10:12]), int(dt14[12:14])
    except ValueError:
        return False
    return (
        1 <= mo <= 12
        and 1 <= d <= 31
        and h <= 23
        and mi <= 59
        and s <= 59
        and y >= 1900
    )


# --- 6.7 メタデータファイル ----------------------------------------------


def check_value_len(rep, where, key, value):
    if isinstance(value, str) and len(value) > MAX_VALUE_LEN:
        rep.error(
            where, "%s の値が %d 文字。上限 4000 文字 (6.7 c))" % (key, len(value))
        )


def check_meta(rep, meta, members, geojsons):
    where = META_NAME
    if not isinstance(meta, dict):
        rep.error(where, "トップレベルが JSON オブジェクトでない")
        return None

    known = {
        "version",
        "title",
        "ttid",
        "code",
        "category",
        "tags",
        "format",
        "payload_type",
        "updated",
        "information_date",
        "author",
        "maintainer",
        "disaster",
        "lgcode",
        "openflg",
        "testflg",
        "character",
        "remark",
        "license_id",
        "license_note",
        "credit",
        "note",
        "entry_num",
        "entry",
    }
    for key in meta:
        if key not in known:
            rep.warn(where, "表5 に無い要素 %r。規格外の独自拡張" % key)
        check_value_len(rep, where, key, meta.get(key))

    required = [
        "version",
        "title",
        "ttid",
        "code",
        "category",
        "tags",
        "format",
        "updated",
        "information_date",
        "author",
        "maintainer",
        "disaster",
        "openflg",
        "testflg",
        "character",
        "license_id",
        "note",
        "entry_num",
        "entry",
    ]
    for key in required:
        if key not in meta or meta[key] is None:
            rep.error(where, "必須要素 %r が無い (表5)" % key)

    version = meta.get("version")
    if version is not None and version != SPEC_VERSION:
        rep.error(
            where, 'version は文字列 "1.1" でなければならない (表5 項番1): %r' % version
        )

    if meta.get("format") not in (None, "SIP4D-ZIP"):
        rep.error(
            where, 'format は "SIP4D-ZIP" 固定 (表5 項番7): %r' % meta.get("format")
        )

    ttid = meta.get("ttid")
    if isinstance(ttid, str) and not TTID_RE.match(ttid):
        rep.error(where, "ttid が 8-4-4-4-12 の16進表記でない (6.8 b)): %r" % ttid)

    code = meta.get("code")
    if isinstance(code, str) and code not in SIP4D_CODES:
        rep.warn(
            where,
            "code %r は表1 の SIP4D情報種別コードに無い。"
            "SIP4D と連接する場合は表1 の値が必須 (6.3)" % code,
        )

    category = meta.get("category")
    if category is not None and category not in CATEGORIES:
        rep.error(where, "category は表6 のいずれか: %r" % category)

    tags = meta.get("tags")
    if tags is not None and (
        not isinstance(tags, list)
        or not tags
        or not all(isinstance(t, str) for t in tags)
    ):
        rep.error(where, "tags は文字列のリストで 1 つ以上必要 (表5 項番6): %r" % tags)

    payload_type = meta.get("payload_type")
    if payload_type is None:
        rep.warn(
            where,
            'payload_type が無い。必須要素だが省略時は "VECTOR" と'
            "みなされる (表5 項番8)。明示することを推奨",
        )
        payload_type = "VECTOR"
    elif payload_type not in PAYLOAD_TYPES:
        rep.error(
            where, "payload_type は VECTOR/RASTER/BINARY のいずれか: %r" % payload_type
        )
    elif payload_type != "VECTOR":
        rep.warn(where, '本仕様では payload_type は "VECTOR" のみ (表5 項番8)')

    for key in ("updated", "information_date"):
        value = meta.get(key)
        if isinstance(value, str) and not DATETIME_RE.match(value):
            rep.error(
                where, "%s は 'YYYY-MM-DDThh:mm:ss'(日本標準時)形式: %r" % (key, value)
            )

    author = meta.get("author")
    if isinstance(author, dict) and not author.get("name"):
        rep.error(where, "author.name は必須 (表5 項番12)")
    maintainer = meta.get("maintainer")
    if isinstance(maintainer, dict):
        if not maintainer.get("name"):
            rep.error(where, "maintainer.name は必須 (表5 項番15)")
        if not maintainer.get("e-mail"):
            rep.error(where, "maintainer.e-mail は必須 (表5 項番16)")

    disaster = meta.get("disaster")
    if isinstance(disaster, dict):
        if not disaster.get("name"):
            rep.error(where, "disaster.name は必須 (表5 項番18)")
        report = disaster.get("report")
        if report is not None and not (isinstance(report, int) and 0 <= report <= 9999):
            rep.error(
                where, "disaster.report は 9999 以下の整数 (表5 項番20): %r" % report
            )

    lgcode = meta.get("lgcode")
    if lgcode is not None:
        if not isinstance(lgcode, list):
            rep.error(where, "lgcode はリスト形式 (表5 項番21): %r" % lgcode)
        else:
            for value in lgcode:
                if not (isinstance(value, str) and re.match(r"^\d{5}$", value)):
                    rep.error(
                        where, "lgcode は地方公共団体コード上5桁の文字列: %r" % value
                    )
    elif "lgcode" in meta:
        rep.warn(where, "lgcode が null。任意要素なので省略するか [] にすること")

    testflg = meta.get("testflg")
    if testflg is not None and testflg not in TESTFLGS:
        rep.error(
            where, "testflg は 通常/訓練/試験 のいずれか (表5 項番23): %r" % testflg
        )

    character = meta.get("character")
    if character is not None and character != "UTF-8":
        rep.error(where, 'character は "UTF-8" 固定 (表5 項番24): %r' % character)

    license_id = meta.get("license_id")
    if license_id is not None and license_id not in LICENSE_IDS:
        rep.error(where, "license_id は表7 のいずれか: %r" % license_id)
    if license_id in LICENSE_NOTE_REQUIRED and not meta.get("license_note"):
        rep.error(
            where,
            "license_id が %s の場合 license_note は必須 (表5 項番27)" % license_id,
        )

    credit = meta.get("credit")
    if credit is not None and not isinstance(credit, list):
        rep.error(where, "credit はリスト形式 (表5 項番28): %r" % credit)

    if isinstance(meta.get("note"), str) and not meta["note"].strip():
        rep.warn(
            where,
            "note が空。必須要素であり、目的/収集方法/更新頻度/用語の"
            "説明を記述することが推奨されている (表5 項番29)",
        )

    entry = meta.get("entry")
    entry_num = meta.get("entry_num")
    if not isinstance(entry, list):
        rep.error(where, "entry はエントリの配列 (表5 項番31)")
        return meta
    if not isinstance(entry_num, int) or entry_num < 1:
        rep.error(where, "entry_num は 1 以上の整数 (表5 項番30): %r" % entry_num)
    elif entry_num != len(entry):
        rep.error(
            where,
            "entry_num(%r) と entry の要素数(%d) が一致しない"
            % (entry_num, len(entry)),
        )

    seen_files = []
    for index, ent in enumerate(entry):
        ewhere = "%s entry[%d]" % (META_NAME, index)
        if not isinstance(ent, dict):
            rep.error(ewhere, "エントリが JSON オブジェクトでない")
            continue
        for key in ("type", "title", "file", "updated"):
            if not ent.get(key):
                rep.error(ewhere, "必須要素 %r が無い (表5 項番32-35)" % key)
        for key in ent:
            if key not in ("type", "title", "file", "updated"):
                rep.warn(ewhere, "表5 に無い要素 %r。規格外の独自拡張" % key)
        if payload_type == "VECTOR" and ent.get("type") not in (None, "GeoJSON"):
            rep.error(
                ewhere,
                'payload_type が VECTOR の場合 type は "GeoJSON": %r' % ent.get("type"),
            )
        updated = ent.get("updated")
        if isinstance(updated, str) and not DATETIME_RE.match(updated):
            rep.error(
                ewhere, "updated は 'YYYY-MM-DDThh:mm:ss'(日本標準時)形式: %r" % updated
            )
        efile = ent.get("file")
        if isinstance(efile, str):
            seen_files.append(efile)
            if efile not in members:
                rep.error(ewhere, "file %r が ZIP 内に存在しない" % efile)
            info = geojsons.get(efile)
            if info and isinstance(code, str) and info["code"] != code:
                rep.error(
                    ewhere,
                    "ファイル名中の情報種別コード %r がメタデータの "
                    "code %r と一致しない" % (info["code"], code),
                )

    for path in geojsons:
        if path not in seen_files:
            rep.error(
                path,
                "この地理空間データファイルが %s の entry に"
                "記載されていない" % META_NAME,
            )
    return meta


# --- 6.4 地理空間データファイル ------------------------------------------


def check_geojson(rep, path, doc, code):
    where = path
    if not isinstance(doc, dict):
        rep.error(where, "トップレベルが JSON オブジェクトでない")
        return set()
    if doc.get("type") != "FeatureCollection":
        rep.error(
            where, 'type は "FeatureCollection" 固定 (表2 項番1): %r' % doc.get("type")
        )
    features = doc.get("features")
    if not isinstance(features, list):
        rep.error(where, "features は地物の配列 (表2 項番2)")
        return set()
    if not features:
        rep.warn(where, "features が空")

    attr_names = set()
    families = {}
    for index, feat in enumerate(features):
        fwhere = "%s[%d]" % (path, index)
        if not isinstance(feat, dict):
            rep.error(fwhere, "地物が JSON オブジェクトでない")
            continue
        if feat.get("type") != "Feature":
            rep.error(
                fwhere, 'type は "Feature" 固定 (表2 項番3): %r' % feat.get("type")
            )
        geom = feat.get("geometry")
        if not isinstance(geom, dict):
            rep.error(fwhere, "geometry が無い (表2 項番4)")
        else:
            gtype = geom.get("type")
            if gtype not in GEOMETRY_TYPES:
                rep.error(fwhere, "geometry.type が不正 (表2 項番5): %r" % gtype)
            else:
                families.setdefault(GEOM_FAMILY[gtype], []).append(index)
            if "coordinates" not in geom:
                rep.error(fwhere, "geometry.coordinates が無い (表2 項番6)")
            else:
                check_coordinates(rep, fwhere, geom.get("coordinates"))
        props = feat.get("properties")
        if not isinstance(props, dict):
            rep.error(fwhere, "properties が無い (表2 項番7)")
            continue
        for name, value in props.items():
            attr_names.add(name)
            if not ATTR_NAME_RE.match(name):
                rep.error(
                    fwhere,
                    "属性名 %r が不正。100文字以内の英数小文字と "
                    "'_' のみ (6.4 e))" % name,
                )
            if isinstance(value, str):
                if len(value) > MAX_VALUE_LEN:
                    rep.error(
                        fwhere,
                        "属性 %s の値が %d 文字。上限4000文字 (表2 項番8)"
                        % (name, len(value)),
                    )
                if DATETIME_ISH_RE.match(value) and not DATETIME_RE.match(value):
                    rep.error(
                        fwhere,
                        "属性 %s の日付は 'YYYY-MM-DDThh:mm:ss'"
                        "(日本標準時)形式でなければならない (表2 項番8): %r"
                        % (name, value),
                    )
            elif isinstance(value, (dict, list)):
                rep.error(
                    fwhere,
                    "属性 %s の値が %s。属性値はスカラ(文字列/数値/null)"
                    % (name, type(value).__name__),
                )

    if len(families) > 1:
        rep.error(
            where,
            "1 つの GeoJSON に複数の幾何形状型が混在している "
            "(6.4 d)/f) 禁止): %s"
            % ", ".join("%s(%d件)" % (k, len(v)) for k, v in families.items()),
        )
    if code in SIP4D_CODES and SIP4D_CODES[code][1] and families:
        expected = SIP4D_CODES[code][1]
        actual = list(families)[0]
        if actual != expected:
            rep.error(
                where,
                "情報種別コード %s は %s 型だが、実際は %s 型 (表1)"
                % (code, expected, actual),
            )

    keys = set()
    for feat in features:
        if isinstance(feat, dict) and isinstance(feat.get("properties"), dict):
            keys.add(tuple(sorted(feat["properties"])))
    if len(keys) > 1:
        rep.warn(
            where,
            "地物ごとに properties のキー構成が異なる (%d 種類)。"
            "属性定義ファイルとの整合が取れなくなる" % len(keys),
        )
    return attr_names


def check_coordinates(rep, where, coords, depth=0):
    if isinstance(coords, list) and coords and isinstance(coords[0], (int, float)):
        if len(coords) < 2:
            rep.error(where, "座標が [経度, 緯度] になっていない: %r" % (coords,))
            return
        lon, lat = coords[0], coords[1]
        if isinstance(lon, bool) or isinstance(lat, bool):
            rep.error(where, "座標値が数値でない: %r" % (coords,))
            return
        if not (-180.0 <= lon <= 180.0):
            rep.error(where, "経度が範囲外: %r" % lon)
        if not (-90.0 <= lat <= 90.0):
            rep.error(where, "緯度が範囲外: %r" % lat)
        return
    if isinstance(coords, list):
        if depth > 4:
            rep.error(where, "coordinates の入れ子が深すぎる")
            return
        for sub in coords:
            check_coordinates(rep, where, sub, depth + 1)
        return
    rep.error(where, "coordinates が配列でない: %r" % (coords,))


# --- 6.5 属性定義ファイル -------------------------------------------------


def check_columns(rep, path, doc, geo_attrs, meta_code, geo_path):
    where = path
    if not isinstance(doc, dict):
        rep.error(where, "トップレベルが JSON オブジェクトでない")
        return
    for key in ("version", "code", "num_column"):
        if doc.get(key) is None:
            rep.error(where, "必須要素 %r が無い (表3)" % key)
    if isinstance(doc.get("version"), str) and not re.match(
        r"^[0-9A-Za-z_]+$", doc["version"]
    ):
        rep.error(
            where, "version は英数文字と '_' のみ (表3 項番1): %r" % doc["version"]
        )
    if meta_code is not None and doc.get("code") != meta_code:
        rep.error(
            where,
            "code %r がメタデータの code %r と一致しない (表3 項番2)"
            % (doc.get("code"), meta_code),
        )

    columns = doc.get("columns")
    if not isinstance(columns, list):
        rep.error(where, "columns は配列 (表3 項番4)")
        return
    num_column = doc.get("num_column")
    if isinstance(num_column, int) and num_column != len(columns):
        rep.error(
            where,
            "num_column(%d) と columns の要素数(%d) が一致しない"
            % (num_column, len(columns)),
        )

    declared = set()
    for index, col in enumerate(columns):
        cwhere = "%s columns[%d]" % (path, index)
        if not isinstance(col, dict):
            rep.error(cwhere, "要素が JSON オブジェクトでない")
            continue
        name = col.get("name")
        if not name:
            rep.error(cwhere, "name は必須 (表3 項番5)")
        else:
            declared.add(name)
            if not ATTR_NAME_RE.match(name):
                rep.error(cwhere, "name %r は100文字以内の英数小文字と '_' のみ" % name)
            if not col.get("jname") and re.match(r"^[a-z0-9_]+$", str(name)):
                rep.error(cwhere, "属性名が英語表記なので jname は必須 (表3 項番6)")
        if "show" not in col:
            rep.error(cwhere, "show は必須 (表3 項番8)")
        elif not isinstance(col["show"], bool):
            rep.error(cwhere, "show は true/false の真偽値: %r" % col["show"])
        ctype = col.get("type")
        if ctype is not None and ctype not in COLUMN_TYPES:
            rep.error(
                cwhere,
                "type は String/Integer/Double/List/Datetime の"
                "いずれか (表3 項番10): %r" % ctype,
            )
        if ctype == "List":
            num_key = col.get("num_key")
            if not isinstance(num_key, int):
                rep.error(cwhere, "type が List の場合 num_key は必須 (表3 項番11)")
            for key in ("key_list", "value_list"):
                lst = col.get(key)
                if not isinstance(lst, list):
                    rep.error(cwhere, "type が List の場合 %s は必須 (表3)" % key)
                elif isinstance(num_key, int) and len(lst) != num_key:
                    rep.error(
                        cwhere,
                        "%s の要素数(%d) が num_key(%d) と一致しない"
                        % (key, len(lst), num_key),
                    )
            conn = col.get("conn_attr_list")
            if (
                isinstance(conn, list)
                and isinstance(num_key, int)
                and len(conn) != num_key
            ):
                rep.error(
                    cwhere,
                    "conn_attr_list の要素数(%d) が num_key(%d) と"
                    "一致しない" % (len(conn), num_key),
                )

    missing = sorted(geo_attrs - declared)
    if missing:
        rep.error(
            where,
            "%s に存在するが属性定義に無い属性: %s"
            % (os.path.basename(geo_path), ", ".join(missing)),
        )
    extra = sorted(declared - geo_attrs)
    if extra:
        rep.warn(
            where,
            "属性定義にあるが %s に存在しない属性: %s"
            % (os.path.basename(geo_path), ", ".join(extra)),
        )


# --- 6.6 凡例ファイル -----------------------------------------------------


def check_style(rep, path, doc, members, geo_attrs):
    where = path
    if not isinstance(doc, dict):
        rep.error(where, "トップレベルが JSON オブジェクトでない")
        return
    for key in ("num_class", "type", "classes"):
        if doc.get(key) is None:
            rep.error(where, "必須要素 %r が無い (表4)" % key)
    gtype = doc.get("type")
    if gtype is not None and gtype not in ("point", "line", "polygon"):
        rep.error(where, "type は point/line/polygon(小文字) (表4 項番2): %r" % gtype)
    column = doc.get("column")
    if isinstance(column, str) and geo_attrs and column not in geo_attrs:
        rep.warn(where, "column %r が地理空間データの属性に無い" % column)
    classes = doc.get("classes")
    if not isinstance(classes, list):
        rep.error(where, "classes は配列 (表4 項番6)")
        return
    if isinstance(doc.get("num_class"), int) and doc["num_class"] != len(classes):
        rep.error(
            where,
            "num_class(%d) と classes の要素数(%d) が一致しない"
            % (doc["num_class"], len(classes)),
        )
    for index, cls in enumerate(classes):
        cwhere = "%s classes[%d]" % (path, index)
        if not isinstance(cls, dict):
            rep.error(cwhere, "要素が JSON オブジェクトでない")
            continue
        if not cls.get("title"):
            rep.error(cwhere, "title は必須 (表4 項番7)")
        if column is not None and "value" not in cls and index != len(classes) - 1:
            rep.warn(cwhere, "column 指定時、value は必須 (表4 項番8)")
        if gtype == "point":
            ptype = cls.get("point_type")
            if ptype not in ("icon", "circle"):
                rep.error(
                    cwhere,
                    "type:point では point_type は icon/circle が"
                    "必須 (表4 項番9): %r" % ptype,
                )
            if "size" not in cls:
                rep.error(cwhere, "type:point では size は必須 (表4 項番16)")
            if ptype == "icon":
                icon = cls.get("icon")
                if not icon:
                    rep.error(cwhere, "point_type:icon では icon は必須 (表4 項番10)")
                else:
                    if not str(icon).lower().endswith(".png"):
                        rep.error(cwhere, "アイコンは PNG 形式 (6.6 d)): %r" % icon)
                    if icon not in members and os.path.basename(icon) not in [
                        os.path.basename(m) for m in members
                    ]:
                        rep.error(cwhere, "アイコンファイル %r が ZIP 内に無い" % icon)
        needs_fill = (gtype == "polygon") or (
            gtype == "point" and cls.get("point_type") == "circle"
        )
        needs_color = needs_fill or gtype == "line"
        for key, need in (
            ("color", needs_color),
            ("stroke", needs_color),
            ("fill", needs_fill),
        ):
            if need and key not in cls:
                rep.error(cwhere, "%s は必須 (表4)" % key)
        for key in ("color", "fill"):
            value = cls.get(key)
            if isinstance(value, str) and not re.match(r"^[0-9A-Fa-f]{6}$", value):
                rep.error(
                    cwhere, "%s は '#' なしの RGB 16進6桁 (表4): %r" % (key, value)
                )
        for key in ("stroke_opacity", "fill_opacity"):
            value = cls.get(key)
            if value is not None and not (
                isinstance(value, (int, float)) and 0.0 <= value <= 1.0
            ):
                rep.error(cwhere, "%s は 0.0〜1.0 (表4): %r" % (key, value))


# --- メイン ---------------------------------------------------------------


def validate(target):
    rep = Report(target)
    try:
        members = load_members(target)
    except (IOError, OSError, zipfile.BadZipFile) as exc:
        rep.error("(input)", "読み込めない: %s" % exc)
        return rep

    if META_NAME not in members:
        rep.error("(zip)", "%s が ZIP 直下に無い (6.2 ⑤ 必須)" % META_NAME)
        others = [m for m in members if os.path.basename(m) == META_NAME]
        if others:
            rep.error(
                "(zip)",
                "%s はサブディレクトリではなく直下に置くこと: %s"
                % (META_NAME, ", ".join(others)),
            )

    geojsons = check_naming(rep, members)

    meta = None
    if META_NAME in members:
        meta = parse_json(rep, META_NAME, members[META_NAME])
        if meta is not None:
            meta = check_meta(rep, meta, members, geojsons)
    meta_code = meta.get("code") if isinstance(meta, dict) else None

    for path, info in geojsons.items():
        doc = parse_json(rep, path, members[path])
        if doc is None:
            continue
        attrs = check_geojson(rep, path, doc, meta_code)
        if info and info["columns"]:
            cdoc = parse_json(rep, info["columns"], members[info["columns"]])
            if cdoc is not None:
                check_columns(rep, info["columns"], cdoc, attrs, meta_code, path)
        if info and info["style"]:
            sdoc = parse_json(rep, info["style"], members[info["style"]])
            if sdoc is not None:
                check_style(rep, info["style"], sdoc, members, attrs)

    accounted = {META_NAME}
    for path, info in geojsons.items():
        accounted.add(path)
        if info:
            if info["columns"]:
                accounted.add(info["columns"])
            if info["style"]:
                accounted.add(info["style"])
    for path in sorted(members):
        if path in accounted:
            continue
        if path.lower().endswith(".png"):
            continue  # アイコンファイルとみなす（凡例側で検査）
        rep.warn(
            path,
            "規格 6.2 が定義する 5 種類のファイルに該当しない。"
            "利活用システムが解釈できる保証はない",
        )
    return rep


def main():
    parser = argparse.ArgumentParser(description="SIP4D-ZIP (JSA-S1016:2023) validator")
    parser.add_argument("targets", nargs="+", help="ZIP ファイルまたはディレクトリ")
    args = parser.parse_args()
    ok = True
    for target in args.targets:
        ok = validate(target).dump() and ok
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
