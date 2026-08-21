# SIP4D-ROS

![SIP4D_ROS](images/sip4d_ros.png)

ROS のセンサデータを [SIP4D-ZIP](https://www.jsa.or.jp/) 形式
(JSA-S1016:2023) に変換して、基盤的防災情報流通ネットワーク SIP4D へ
共有するためのパッケージ。

### Data upload status
<img src="https://github.com/sugikazu75/sip4d_ros/actions/workflows/upload_test.yaml/badge.svg" height="50">

## 構成

収集・パック・検証・アップロードの 4 段に分かれていて、その間を
**capture** という中間形式が繋ぐ。

```
[1] collect          [2] pack → [3] validate → [4] upload
  ROS 依存      ‖       ROS 非依存（純 Python）
                ‖
   ROS トピック ─→ capture/ ─→ .zip ─→ 検証 ─→ SIP4D
```

ROS が要るのは収集だけ。同じ capture から何度でも pack し直せるので、
プロファイルを直すたびに bag を再生する必要がない。

```
src/sip4d_ros/
├── core/         record  capture  profile  payload           ← ROS 非依存
│                 builder  validator  pack  unpack  upload
├── collectors/   base  image_gps  imu                        ← ROS 依存はここだけ
└── profiles/     imu.yaml  drone_images.yaml  ci_test.yaml
```

## 使い方

### 1. 収集 — capture を作る

bag から:

```bash
roslaunch sip4d_ros collect.launch task:=drone_images \
    bagfile:=$(rospack find sip4d_ros)/sequence03.bag output:=/tmp/cap1
```

実機のトピックから:

```bash
rosrun sip4d_ros sip4d_collect.py _task:=imu _output:=/tmp/cap1 \
    _topic:=/imu _msg_type:=sensor_msgs/Imu _window_sec:=60.0
```

`task` は `drone_images` か `imu`。データが `_timeout` 秒途絶えると
bag 再生が終わったとみなして自動で終了する。

できあがる capture:

```
/tmp/cap1/
├── capture.json    収集元・件数などの素性
├── records.jsonl   1 行 1 レコード
└── files/          画像や CSV の実体
```

### 2〜4. パック・検証・アップロード

ここから先は ROS が要らない。

```bash
rosrun sip4d_ros sip4d_pack.py     /tmp/cap1 --profile drone_images -o out.zip
rosrun sip4d_ros sip4d_validate.py out.zip
rosrun sip4d_ros sip4d_upload.py   -f out.zip
```

`sip4d_validate.py` は規格 6.2〜6.7 を検査し、ERROR があれば終了コード 1 を返す。
アップロード前のゲートとして使える:

```bash
python3 scripts/sip4d_validate.py out.zip && python3 scripts/sip4d_upload.py -f out.zip
```

### 受け取り側 — 埋め込んだファイルを取り出す

画像や CSV は base64 で分割して地物の属性に埋めてある。この復元規約は
規格には無いローカルなものなので、データを渡す相手にはこのツールも渡す。

```bash
rosrun sip4d_ros sip4d_unpack.py out.zip ./restored
```

復元されたファイルは元とバイト単位で同一。画像は普通の JPEG として開ける。

### 常時運用 — 収集から送信まで回し続ける

```bash
roslaunch sip4d_ros pipeline.launch task:=imu profile:=imu \
    upload_interval_sec:=3600
```

一定時間ぶんを 1 つの capture にまとめて pack → validate → upload する。
検証で ERROR が出たものは送信しない。`dry_run:=true` で送信だけ止められる。

## タスクを追加する

タスクごとの差は 2 つに分かれる。

**プロファイル** (`src/sip4d_ros/profiles/*.yaml`) に、メタデータの素性・
列定義・位置の出所・ペイロードの運び方を宣言する。

```yaml
title: ルンバの加速度センサ値
code: "99-999-99"
ttid: "ad59cba9-19f9-090e-1fe8-3894542b747b"   # 災害が変わったら手で振り直す
category: その他
note: |
  (1) 目的 ... (2) 収集方法 ... (3) 更新頻度 ... (4) 用語の説明 ...
author: {name: ..., e-mail: ...}

geometry: fixed                                 # from_record | fixed
fixed_point: [139.76203972339508, 35.714297871887894]
payload:
  kind: embed_base64                            # embed_base64 | attributes | icon
  data_schema: imu.acc.v1
  stride: 2000

entry_title: 振動情報
timestamp_column: timestamp
columns:
  - {name: timestamp,  jname: 収集時刻,   type: Datetime}
  - {name: sample_num, jname: サンプル数, type: Integer}
```

`encoded_data_segN` などの列は実データの最大分割数から pack が自動生成するので
YAML には書かない。`num_column` の不整合が起きない。

**収集器** (`src/sip4d_ros/collectors/`) は、購読するトピックとサンプリング
判定だけを書く。SIP4D-ZIP の規約は持たず、`Record` を capture に流すだけ。

```python
Record(t=stamp, lat=lat, lon=lon,
       attrs={"filename": name, "heading": heading},
       files=[writer.add_file(name, jpeg_bytes)])
```

`scripts/sip4d_collect.py` の `BUILDERS` に 1 行足すと `_task:=` で選べる。

## ペイロードの運び方

規格が ZIP に入れることを認めるのは 5 種類のファイルだけで、画像や CSV を
そのまま同梱する方法は定義されていない。そこで base64 にして属性値
(4000 文字以内) に分割して埋める。

| タスク | `data_type` | `data_schema` | 自己記述の担い手 |
|---|---|---|---|
| IMU | `text/csv` | `imu.acc.v1` | CSV のヘッダ行 |
| ドローン画像 | `image/jpeg` | `drone.oblique.v1` | JPEG のマジックバイト |

いずれもファイル形式が既に自己記述しているので、独自の包み紙は要らない。
単位や `frame_id` のように CSV に書けない情報は、メタデータの `note`
「(4) 用語の説明」に書く。

ZIP 圧縮すると base64 の 4/3 膨張は DEFLATE がほぼ取り戻すので、
サイズ上の不利はほとんどない (実測 +1.9%)。

PNG をファイルのまま入れられるのは、凡例ファイルが参照する
**アイコンファイル**としてのみ (規格 6.2 ④ / 6.6 d)。`payload.kind: icon`
がこれにあたる。

## 開発

```bash
pip install pyyaml pytest requests
python -m pytest test/ -q
```

収集器のテストは `rospy` が無い環境では skip される。CI では
fixture の圧縮 → 検証 → 往復 → アップロードまでを毎日通している。

認証情報は環境変数 `SIP4D_UPLOAD_USER` / `SIP4D_UPLOAD_PASSWD` /
`SIP4D_UPLOAD_URL` を優先し、無ければリポジトリ直下の `userdata.json` を見る。

## 参考

- JSA-S1016:2023 災害情報共有のための共通データフレームワーク－SIP4D-ZIP
- 防災科研の検証プログラム: https://api.sip-bousai.jp/sip4d_zipchecker/
  (規格違反があっても通ることがあるので、`sip4d_validate.py` で確認すること)
