# Airport_Robot

TriOrb BASE で空港貨物倉庫のカゴ車を搬送する「A方式（全輪リフト牽引式）」のシミュレーションです。
Windows の Isaac Sim で倉庫とロボットを動かし、WSL2 の ROS 2 から TriOrb の API で操作します。

TriOrb BASE が、走行モーターのないリフト台車をカゴ車の下へ後退で入れ、カゴ車を持ち上げ、台車ごと牽引します。
1台で次の5つの搬送を続けて行います。

| 順 | 区間 |
|---|---|
| 1 | 荷下ろし場 → ベルトコンベア投入口 |
| 2 | ベルトコンベア投入口 → 荷下ろし場（空のカゴ車） |
| 3 | X線出口 → 保管場 |
| 4 | 保管場 → ULD組み付け場 |
| 5 | ULD組み付け場 → 荷下ろし場（空のカゴ車） |

## 必要なもの

- Windows 11、Isaac Sim 6.2（`C:\isaacsim` に置いた場合の手順です。違う場所なら `scripts/run_isaac_sim.bat` の `ISAAC_ROOT` を変えてください）
- WSL2 の Ubuntu 22.04、ROS 2 Humble

WSL から `127.0.0.1` で Windows 側に接続できる必要があります（WSL の mirrored ネットワークで確認）。

## 動かし方

1. Windows で Isaac Sim 側を起動します。画面が開き、ROS 側の接続を待ちます。

   ```powershell
   .\scripts\run_isaac_sim.bat
   ```

2. WSL2 で ROS 側を起動します。初回は自動でビルドします。

   ```bash
   ./scripts/run_ros_wsl.sh
   ```

シミュレーション時間で約15分で、5つの搬送が終わります。

### オプション

| 起動するもの | オプション | 内容 |
|---|---|---|
| `run_isaac_sim.bat` | `--headless` | 画面なしで実行 |
| | `--selftest` | ROS なしで全搬送を実行し、`selftest_report.txt` に結果を書く |
| | `--max-time 600` | シミュレーション時間600秒で終了 |
| | `--port 24200` | 通信ポートを変える（ROS 側は `isaac_port:=24200`） |
| | `--roof` | 屋根を表示 |
| `run_ros_wsl.sh` | `mission:=false` | 搬送を自動で始めず、自分で API を操作する |
| | `rviz:=false` | RViz を起動しない |

## 構成

| 場所 | 内容 |
|---|---|
| `isaac/triorb_sim.py` | シミュレーション本体 |
| `isaac/layout.py` | 倉庫の配置と寸法 |
| `isaac/models.py`, `meshkit.py`, `scene_builder.py` | 設備とカゴ車の形、シーンの組み立て |
| `isaac/triorb_body.py` | TriOrb 本体の形 |
| `isaac/official_model.py`, `towed_dolly.py` | リフト台車のモデルの読み込みと、牽引される台車の物理 |
| `assets/official_model/urdf` | リフト台車の3Dモデル（URDF と STL。設計者の許可を得て掲載） |
| `isaac/replay_tow.py` | 走行記録から3D動画を作る |
| `ros2_ws/src/triorb_sim_bridge` | ROS 2 ノード（下の表） |
| `ros2_ws/src/TriOrb-ROS2-Types` | TriOrb 公式の ROS 2 型 |
| `scripts/check_routes.py` | 経路が壁、設備、ほかのカゴ車に当たらないかを調べる |
| `scripts/tow_figs.py`, `plot_flow.py`, `compose_videos.py`, `render_*.py` | 走行記録から図、画像、動画を作る |
| `scripts/build_tow_deck.py` | 図、画像、動画から PPT を作る |
| `scripts/build_flow_deck.py`, `build_model_slide.py` | 以前の版（連結部を固定）の PPT 用。`build_flow_deck.py` の部品は `build_tow_deck.py` も使う |
| `scripts/test_*.py`, `plan_preview.py`, `dump_plan.py` | 台車の後退や経路の試験 |

| ROS 2 ノード | 役割 |
|---|---|
| `isaac_link` | Isaac Sim と ROS 2 を TCP でつなぐ |
| `api_emulator` | 実機の TriOrb の代わりに API を受け付ける |
| `a_method_mission` | 5つの搬送を順に実行する。手順は `routes.py`、台車を考えた経路計算は `tow_planner.py` |

## 主なトピック

名前の先頭に `/triorb01` が付きます。

| 向き | トピック | 型 | 内容 |
|---|---|---|---|
| 指令 | `drive/run_vel` | `triorb_drive_interface/TriorbRunVel3` | 速度指令（牽引走行はすべてこれ） |
| 指令 | `drive/run_lifter` | `std_msgs/String` | `up` / `down` |
| 指令 | `drive/wakeup` | `std_msgs/Empty` | モーター起動 |
| 配信 | `vslam/robot_pose` | `triorb_drive_interface/TriorbPos3` | 位置（毎秒10回） |
| 配信 | `robot/status` | `triorb_static_interface/RobotStatus` | 状態（毎秒2回） |
| 配信 | `lifter/result` | `std_msgs/String` | リフトの完了 |

手動で動かす例（ROS 側を `mission:=false` で起動したあと、別の WSL の画面で）

```bash
source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash
ros2 topic pub -1 /triorb01/drive/wakeup std_msgs/msg/Empty
ros2 topic pub -r 10 /triorb01/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
```

## 走行記録と図

走行のたびに `logs/flow_<日時>/` に記録が残ります。図と動画は次の手順で作ります。

```bash
# WSL（numpy、matplotlib が必要）
python3 scripts/tow_figs.py logs/flow_<日時> --lang ja
```

```powershell
# Windows（ffmpeg が必要）
C:\isaacsim\python.bat isaac\replay_tow.py --log logs\flow_<日時> --out logs\replay_tow
```

```bash
# WSL（地図と時刻を重ねる）
python3 scripts/compose_videos.py logs/flow_<日時> logs/replay_tow --out docs/videos_official
```

PPT は、上の図と動画に加えてモデルの画像を作ってから出力します（python-pptx が必要）。

```powershell
C:\isaacsim\python.bat scripts\render_model.py
```

```bash
python3 scripts/build_tow_deck.py --log logs/flow_<日時> --lang ja
```

経路や置き場を変えるときは `routes.py` と `layout.py` を編集し、先に干渉を確認してください。

```powershell
C:\isaacsim\python.bat scripts\check_routes.py
```

## 結果（2026-12-29）

ROS 2 経由の通し走行で、5つの搬送をすべて完了しました。

| 項目 | 値 |
|---|---|
| 所要時間、走行距離 | 14.6 分、254 m（うち後退 32 m） |
| カゴ車を下ろした位置のずれ | 最大 10 mm |
| 連結部の角度 | 最大 20°（設計の範囲は ±25°） |
| 壁、設備、ほかのカゴ車との最小のすき間 | 25 cm |

## 仮定と未確認の点

- **TriOrb の形**：公開されている CAD がないため、公表寸法と公式の製品画像から作った再現です。前後の長さと走行中心は推定です。
- **台車の後ろ2輪**：直進方向に固定しています。設計モデルは4輪とも自在キャスターですが、そのまま後退させると台車が横へ流れます。`towed_dolly.py` の `PARAM["rear_lock"]` を 0 にすると4輪自在になります。
- **カゴ車**：外形は 1,000 × 800 × 1,700 mm です。下面の高さ 150 mm とキャスターの位置は仮定で、実測していません。
- **質量**：台車 40 kg、カゴ車 30 kg、荷物 60 kg は仮定です。
- **位置**：誤差のない正確な値を使っています。カメラによる位置の誤差は入っていません。
- **連結部の角度**：シミュレーションの値を直接読んでいます。実機ではピン部に角度センサが必要です。
- **後退中の障害物**：後方の障害物検知はありません。
- **倉庫の寸法と置き場**：平面図からの見積もりで、仮置きの位置を含みます。

## 第三者のコード

`ros2_ws/src/TriOrb-ROS2-Types` は [TriOrb-Inc/TriOrb-ROS2-Types](https://github.com/TriOrb-Inc/TriOrb-ROS2-Types)（コミット `ce8845a`、Apache License 2.0）のコピーです。ライセンスは同じフォルダの `LICENSE` にあります。
