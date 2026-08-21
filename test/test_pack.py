# -*- coding: utf-8 -*-
"""capture -> pack -> validate -> unpack の往復を検証する。ROS 非依存。"""
import json
import os
import zipfile

import pytest

from sip4d_ros.core import profile as profile_mod
from sip4d_ros.core.capture import CaptureReader, CaptureWriter
from sip4d_ros.core.pack import PackError, pack
from sip4d_ros.core.record import Record
from sip4d_ros.core.unpack import unpack
from sip4d_ros.core.validator import validate

FIXTURE = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "fixtures", "capture_ci"
)


def assert_valid(zip_path):
    report = validate(zip_path)
    assert not report.errors, "規格違反: %s" % report.errors
    assert not report.warns, "警告: %s" % report.warns


# --- capture ---------------------------------------------------------------


def test_capture_roundtrip(tmp_path):
    directory = str(tmp_path / "cap")
    with CaptureWriter(directory, task="unit") as writer:
        rel = writer.add_file("a.txt", b"hello")
        writer.append(Record(t=100.0, lat=35.0, lon=139.0, attrs={"n": 1}, files=[rel]))
        writer.append(Record(t=200.0, attrs={"n": 2}))

    reader = CaptureReader(directory)
    assert reader.task == "unit"
    assert reader.meta["record_num"] == 2
    records = list(reader.records())
    assert len(records) == 2
    assert records[0].has_position()
    assert not records[1].has_position()
    assert reader.read_file(records[0].files[0]) == b"hello"


def test_capture_rejects_missing_file(tmp_path):
    with CaptureWriter(str(tmp_path / "cap"), task="unit") as writer:
        with pytest.raises(ValueError, match="参照するファイルが無い"):
            writer.append(Record(t=1.0, files=["files/nope.bin"]))


def test_capture_rejects_escaping_path(tmp_path):
    directory = str(tmp_path / "cap")
    with CaptureWriter(directory, task="unit"):
        pass
    reader = CaptureReader(directory)
    with pytest.raises(ValueError, match="capture の外"):
        reader.read_file("../../etc/passwd")


def test_record_requires_t():
    with pytest.raises(ValueError, match="必須キー 't'"):
        Record.from_dict({"lat": 1.0})


# --- profile ---------------------------------------------------------------


@pytest.mark.parametrize("name", profile_mod.available())
def test_bundled_profiles_load(name):
    prof = profile_mod.load(name)
    assert prof.title
    assert prof.columns


def test_profile_requires_ttid(tmp_path):
    path = tmp_path / "bad.yaml"
    path.write_text(
        "title: t\ncode: '99-999-99'\ncategory: その他\nnote: n\n"
        "author: {name: a, e-mail: a@example.jp}\n"
        "columns: [{name: x, jname: エックス}]\n",
        encoding="utf-8",
    )
    with pytest.raises(profile_mod.ProfileError, match="必須キーが無い.*ttid"):
        profile_mod.load(str(path))


def test_profile_rejects_bad_ttid(tmp_path):
    path = tmp_path / "bad.yaml"
    path.write_text(
        "title: t\ncode: '99-999-99'\nttid: not-a-uuid\ncategory: その他\nnote: n\n"
        "author: {name: a, e-mail: a@example.jp}\n"
        "columns: [{name: x, jname: エックス}]\n",
        encoding="utf-8",
    )
    with pytest.raises(profile_mod.ProfileError, match="ttid"):
        profile_mod.load(str(path))


def test_profile_fixed_requires_point(tmp_path):
    path = tmp_path / "bad.yaml"
    path.write_text(
        "title: t\ncode: '99-999-99'\nttid: c1000000-0000-4000-8000-000000000001\n"
        "category: その他\nnote: n\ngeometry: fixed\n"
        "author: {name: a, e-mail: a@example.jp}\n"
        "columns: [{name: x, jname: エックス}]\n",
        encoding="utf-8",
    )
    with pytest.raises(profile_mod.ProfileError, match="fixed_point"):
        profile_mod.load(str(path))


# --- pack ------------------------------------------------------------------


def test_ci_fixture_packs_and_validates(tmp_path):
    prof = profile_mod.load("ci_test")
    out = str(tmp_path / "ci.zip")
    result = pack(FIXTURE, prof, out)

    assert result.feature_num == 1
    assert result.max_segments == 1
    assert result.skipped_no_position == 0
    assert_valid(out)


def test_ci_fixture_unpacks_byte_identical(tmp_path):
    prof = profile_mod.load("ci_test")
    out = str(tmp_path / "ci.zip")
    pack(FIXTURE, prof, out)

    extracted = unpack(out, str(tmp_path / "restored"))
    assert len(extracted) == 1
    item = extracted[0]
    assert item.schema == "imu.acc.v1"

    original = os.path.join(FIXTURE, "files", "ci_sample.txt")
    with open(original, "rb") as a, open(item.path, "rb") as b:
        assert a.read() == b.read()


def test_naming_follows_spec(tmp_path):
    prof = profile_mod.load("ci_test")
    out = str(tmp_path / "ci.zip")
    pack(FIXTURE, prof, out)
    names = sorted(zipfile.ZipFile(out).namelist())
    assert names[2] == "sip4d_zip_meta.json"
    stem = names[0][: -len(".geojson")]
    provider, code, stamp, seq = stem.split("_")
    assert provider == "082"
    assert code == "99-999-99"
    assert len(stamp) == 14 and stamp.isdigit()
    assert seq == "1"
    assert names[1] == stem + "_columns.json"


def test_metadata_uses_spec_version(tmp_path):
    prof = profile_mod.load("ci_test")
    out = str(tmp_path / "ci.zip")
    pack(FIXTURE, prof, out)
    with zipfile.ZipFile(out) as zf:
        meta = json.loads(zf.read("sip4d_zip_meta.json"))
    assert meta["version"] == "1.1"
    assert meta["ttid"] == prof.ttid
    assert meta["payload_type"] == "VECTOR"
    assert meta["entry_num"] == len(meta["entry"])


def test_ttid_stable_across_runs(tmp_path):
    """同一情報種別・別時刻のデータは同じ TTID でなければならない (規格 6.8)。"""
    prof = profile_mod.load("ci_test")
    ttids = []
    for i in range(2):
        out = str(tmp_path / ("r%d.zip" % i))
        pack(FIXTURE, prof, out)
        with zipfile.ZipFile(out) as zf:
            ttids.append(json.loads(zf.read("sip4d_zip_meta.json"))["ttid"])
    assert ttids[0] == ttids[1]


def test_from_record_skips_unpositioned(tmp_path):
    """測位できないレコードに既定座標を与えず、捨てて数える。"""
    directory = str(tmp_path / "cap")
    with CaptureWriter(directory, task="drone_images") as writer:
        rel = writer.add_file("image_000001.jpg", b"\xff\xd8\xff\xe0 fake jpeg")
        writer.append(
            Record(
                t=1514524459.0,
                lat=-33.0395,
                lon=-60.8811,
                attrs={"filename": "image_000001.jpg", "heading": 99.4},
                files=[rel],
            )
        )
        rel2 = writer.add_file("image_000002.jpg", b"\xff\xd8\xff\xe0 other")
        writer.append(
            Record(
                t=1514524460.0,
                attrs={"filename": "image_000002.jpg", "heading": 12.3},
                files=[rel2],
            )
        )

    prof = profile_mod.load("drone_images")
    out = str(tmp_path / "d.zip")
    result = pack(directory, prof, out)

    assert result.feature_num == 1
    assert result.skipped_no_position == 1
    assert_valid(out)


def test_pack_rejects_undeclared_attribute(tmp_path):
    directory = str(tmp_path / "cap")
    with CaptureWriter(directory, task="ci_test") as writer:
        rel = writer.add_file("x.txt", b"data")
        writer.append(Record(t=1.0, attrs={"sample_num": 1, "bogus": 2}, files=[rel]))
    with pytest.raises(ValueError, match="bogus"):
        pack(directory, profile_mod.load("ci_test"), str(tmp_path / "x.zip"))


def test_pack_rejects_empty_capture(tmp_path):
    directory = str(tmp_path / "cap")
    with CaptureWriter(directory, task="ci_test"):
        pass
    with pytest.raises(PackError, match="レコードが 1 件も無い"):
        pack(directory, profile_mod.load("ci_test"), str(tmp_path / "x.zip"))


def test_segments_padded_to_max(tmp_path):
    """大きさの違うファイルが混ざっても列構成が揃う。"""
    directory = str(tmp_path / "cap")
    with CaptureWriter(directory, task="drone_images") as writer:
        for i, size in enumerate((100, 5000)):
            rel = writer.add_file("f%d.jpg" % i, b"\xff\xd8" + b"x" * size)
            writer.append(
                Record(
                    t=1514524459.0 + i,
                    lat=35.0,
                    lon=139.0,
                    attrs={"filename": "f%d.jpg" % i, "heading": 0.0},
                    files=[rel],
                )
            )
    prof = profile_mod.load("drone_images")
    out = str(tmp_path / "p.zip")
    result = pack(directory, prof, out)
    assert result.max_segments >= 4
    assert_valid(out)

    with zipfile.ZipFile(out) as zf:
        geo_name = [n for n in zf.namelist() if n.endswith(".geojson")][0]
        features = json.loads(zf.read(geo_name))["features"]
    assert len(features) == 2
    assert set(features[0]["properties"]) == set(features[1]["properties"])

    restored = unpack(out, str(tmp_path / "out"))
    assert {r.size for r in restored} == {102, 5002}


# --- unpack ----------------------------------------------------------------


def test_unpack_sanitises_path(tmp_path):
    """data_name にディレクトリが入っていても展開先の外に書かない。"""
    prof = profile_mod.load("ci_test")
    out = str(tmp_path / "ci.zip")
    pack(FIXTURE, prof, out)

    tampered = str(tmp_path / "evil.zip")
    with zipfile.ZipFile(out) as src, zipfile.ZipFile(tampered, "w") as dst:
        for info in src.infolist():
            raw = src.read(info.filename)
            if info.filename.endswith(".geojson"):
                doc = json.loads(raw)
                doc["features"][0]["properties"]["data_name"] = "../../escaped.txt"
                raw = json.dumps(doc, ensure_ascii=False).encode("utf-8")
            dst.writestr(info.filename, raw)

    target = tmp_path / "restored"
    extracted = unpack(tampered, str(target))
    assert os.path.basename(extracted[0].path) == "escaped.txt"
    assert os.path.dirname(os.path.abspath(extracted[0].path)) == str(target)
    assert not (tmp_path.parent / "escaped.txt").exists()


def test_unpack_detects_truncation(tmp_path):
    prof = profile_mod.load("ci_test")
    out = str(tmp_path / "ci.zip")
    pack(FIXTURE, prof, out)

    tampered = str(tmp_path / "broken.zip")
    with zipfile.ZipFile(out) as src, zipfile.ZipFile(tampered, "w") as dst:
        for info in src.infolist():
            raw = src.read(info.filename)
            if info.filename.endswith(".geojson"):
                doc = json.loads(raw)
                props = doc["features"][0]["properties"]
                props["encoded_data_seg0"] = props["encoded_data_seg0"][:40]
                raw = json.dumps(doc, ensure_ascii=False).encode("utf-8")
            dst.writestr(info.filename, raw)

    with pytest.raises(ValueError, match="data_size"):
        unpack(tampered, str(tmp_path / "restored"))
