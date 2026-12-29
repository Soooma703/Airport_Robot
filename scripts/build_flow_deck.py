#!/usr/bin/env python3
"""Build the "simulation vs. design specification" deck from the plot_flow.py outputs.

    python3 scripts/build_flow_deck.py [--lang en|ja] [--fig docs/images/flow_check] [--out docs/<name>.pptx]

Needs python-pptx (WSL: pip3 install --user python-pptx).  The figures, metrics.json and
series.json come from scripts/plot_flow.py (run it with the same --lang); the photo comes
from docs/images/flow/.
"""
import argparse
import csv
import json
import os

from pptx import Presentation
from pptx.chart.data import CategoryChartData, XyChartData
from pptx.dml.color import RGBColor
from pptx.enum.chart import XL_CHART_TYPE, XL_LABEL_POSITION, XL_LEGEND_POSITION, XL_MARKER_STYLE
from pptx.enum.shapes import MSO_SHAPE
from pptx.enum.text import MSO_ANCHOR, PP_ALIGN
from pptx.oxml.ns import qn
from pptx.util import Inches, Pt

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

LANG = "en"
HEAD = "Arial Rounded MT Bold"        # same faces as the 9 Dec progress report
BODY = "Arial"
HEAD_BOLD = False
C = dict(title="182A38", sub="475D68", navy="12394A", teal="087B78", border="C4D3D9", rose="9B315F", blue="006486",
         ink="191919", ink2="666666", grid="E7E7E7", panel="F4F7F9", white="FFFFFF",
         good="0A7A1C", goodbg="E3F5E6", warn="8A5A00", warnbg="FEF3D6", bad="A52424", badbg="FBE1E1", na="666666", nabg="EEEEEE")
SERIES = ["257DE0", "F47230", "00B894", "F2A600", "EE7FAC"]
MARK = {"ok": ("\u2713", "good", "goodbg"), "warn": ("\u25B3", "warn", "warnbg"), "bad": ("\u2717", "bad", "badbg"), "na": ("\u2013", "na", "nabg")}
SPOT = {"unload_1": "unloading area", "unload_2": "unloading area", "infeed": "belt-conveyor infeed", "xray_exit": "X-ray exit",
        "storage": "storage (free slot)", "storage_k7": "storage (flight cart)", "uld": "ULD build-up station"}
ROLE_SPEC = {"R1": "unloading area \u2192 conveyor entrance", "R2": "X-ray exit \u2192 storage / sorting",
             "R3": "storage \u2192 ULD build-up station", "R4": "conveyor / ULD station \u2192 unloading area"}

# English source strings -> Japanese.  Templates keep their {placeholders}.
JA = {
    "unloading area": "荷下ろし場", "belt-conveyor infeed": "ベルトコンベア投入口", "X-ray exit": "X線出口", "storage (free slot)": "保管場（空き枠）",
    "storage (flight cart)": "保管場（便別台車）", "ULD build-up station": "ULD組み付け場",
    "unloading area \u2192 conveyor entrance": "荷下ろし場 → コンベア入口", "X-ray exit \u2192 storage / sorting": "X線出口 → 保管・仕分け",
    "storage \u2192 ULD build-up station": "保管場 → ULD組み付け場", "conveyor / ULD station \u2192 unloading area": "コンベア／ULD場 → 荷下ろし場",
    "R1 Feed transport": "R1 投入搬送", "R4 Empty-cart return": "R4 空台車返却", "R2 Post-inspection transport": "R2 検査後搬送", "R3 ULD supply": "R3 ULD供給",
    "{lo} m": "{lo} m", "{lo} to {hi} m": "{lo}〜{hi} m",
    # summary table
    "Transport cycle: 6 API steps in order": "搬送サイクル：APIの6手順の順序", "18/11 p.9": "11/18 p.9", "18/11 p.13": "11/18 p.13", "18/11 p.7": "11/18 p.7",
    "all 5 transports: wake-up, set_pos, align_pos, lifter up, set_path, lifter down; R4 starts docked, so steps 2-3 are skipped":
        "5搬送とも wakeup, set_pos, align_pos, リフト上げ, set_path, リフト下げ の順。R4は連結済みで始まるため手順2-3は省略",
    "Robot roles R1 to R4": "ロボットの役割 R1〜R4",
    "R1, R2, R3 and R4 (twice) run between the specified zones; nothing else is moved by the robot": "R1, R2, R3, R4（2回）を指定ゾーン間で実行。ロボットが他の物を動かしていない",
    "Max speed 0.65 m/s": "最高速度 0.65 m/s", "{v} m/s empty, {vt} m/s towing a cart": "空荷 {v} m/s、台車牽引時 {vt} m/s",
    "Stops within millimetres at hand-over": "受け渡し点でmm単位で停止",
    "{e0} to {e1} mm from the target (emulated set_pos stops at a 10 mm tolerance)": "目標から {e0}〜{e1} mm（エミュレートした set_pos の停止許容差は 10 mm）",
    "Aisle width with cart: 1.20 m": "台車込みの通路幅 1.20 m", "12/9 p.10": "12/9 p.10", "12/9 p.11": "12/9 p.11", "12/9 p.12": "12/9 p.12", "12/9 p.14": "12/9 p.14",
    "swept width {w} m (cart 0.80 m across the aisle + {xt} mm path deviation)": "掃引幅 {w} m（通路横方向の台車幅 0.80 m ＋ 経路ずれ {xt} mm）",
    "0.10 m margin on all sides": "全周 0.10 m の余裕",
    "{g1} m or more everywhere except {g} m to the roller infeed when the empty train turns at the conveyor junction":
        "ほぼ {g1} m 以上。ただしコンベア手前の交差点で空荷の列車が旋回する際、ローラー投入口まで {g} m",
    "Turn in place inside a 1.48 m circle": "直径 1.48 m の円内でその場旋回",
    "{s0} to {s1} m swept diameter ({s2} m with margin): wider than a 3 m aisle, so turns only at intersections":
        "掃引直径 {s0}〜{s1} m（余裕込み {s2} m）。3 m通路より広く、旋回できるのは交差点のみ",
    "Line-up room in front of the cart: 1.49 m": "台車手前の位置合わせ助走 1.49 m",
    "{l0} to {l1} m from the robot's rear to the far edge of the cart": "ロボット後端から台車奥端まで {l0}〜{l1} m",
    "Total length with cart: 0.80 m": "台車込み全長 0.80 m", "{L} m docked train (robot + 1.10 m tow bar + cart)": "連結した列車 {L} m（ロボット＋1.10 m牽引バー＋台車）",
    "Cart clearance, 32 mm drive height": "台車の床下すき間、走行高さ 32 mm",
    "not tested: the model assumes a 140 mm cart floor, 115 mm deck and 60 mm stroke": "未検証：モデルは台車床 140 mm、デッキ 115 mm、ストローク 60 mm を仮定",
    "No collisions, other carts untouched": "衝突なし、他の台車は不動", "sim check": "シム検証",
    "0 mm displacement of the {n} other carts; route sweep check OK": "他の{n}台の台車の移動 0 mm。経路の掃引チェック OK",
    # 1 title
    "Airport Cargo Handling  |  Simulation check": "空港貨物ハンドリング ｜ シミュレーション検証",
    "A-method transport flow: simulation vs. design specification": "A方式 搬送フロー：シミュレーション結果と設計仕様の突き合わせ",
    "TriOrb BASE with a lift dolly (all-wheel lift towing) running the four robot roles of the progress reports in the airport cargo warehouse model, "
    "checked against the dimensions, speeds and API cycle in the reports of 18 Nov and 9 Dec 2026":
        "リフト台車を牽引するTriOrb BASE（全輪リフト牽引式）で、進捗報告の4つのロボット役割を空港貨物倉庫モデル上で実行し、"
        "11月18日・12月9日の報告書にある寸法・速度・APIサイクルと比較した",
    "{n} transports": "{n}搬送", "R1, R4, R2, R3, R4 in one run": "R1, R4, R2, R3, R4 を1回の通し走行で", "{d} m / {m} min": "{d} m / {m}分",
    "driven in simulated time": "シミュレーション時間での走行距離と所要時間", "Isaac Sim + ROS 2": "Isaac Sim + ROS 2",
    "physics, TriOrb API emulator, logged at 10 Hz": "物理演算、TriOrb APIエミュレータ、10 Hzで記録",
    "{date}  |  run {run}  |  figures: scripts/plot_flow.py": "{date} ｜ 走行 {run} ｜ 図: scripts/plot_flow.py",
    # 2 summary
    "Executive summary": "要約",
    "The A-method train completes the whole flow; turning and line-up need more room than the under-cart design assumed":
        "A方式の列車は全フローを完走。旋回と位置合わせには台車下潜り込み案の想定より広い場所が要る",
    "{ok} of {n} checks met, {warn} partly met, {bad} not met, {na} not tested, from one logged run of all five transports":
        "{n}項目中 {ok}項目を満たし、{warn}項目は一部、{bad}項目は未達、{na}項目は未検証（5搬送を1回通した記録から）",
    "{n} of {n}": "{n}/{n}", "transports completed in the designed order, 0 collisions, other carts untouched": "搬送を設計どおりの順序で完了。衝突0、他の台車は動かず",
    "{v} m/s": "{v} m/s", "top speed, below the 0.65 m/s limit ({vt} m/s while towing)": "最高速度。上限0.65 m/s以下（牽引時 {vt} m/s）",
    "\u2264 {e} mm": "\u2264 {e} mm", "placement error at the five hand-over points": "5か所の受け渡し点での置き位置誤差",
    "{d} m": "{d} m", "swept circle when turning with a cart, against 1.48 m in the under-cart design": "台車を牽引してその場旋回したときの掃引円（台車下潜り込み案は 1.48 m）",
    "Checks against the two reports": "2つの報告書との照合",
    # 3 set-up
    "Set-up": "構成", "One TriOrb pushes a lift dolly under the cage cart, lifts it 60 mm and tows it along the warehouse aisles":
        "1台のTriOrbがリフト台車をカゴ車の下に押し込み、60 mm持ち上げて倉庫の通路を牽引する",
    "Plan of the recorded run with the five transports; numbers mark where each one starts": "記録した走行の平面図と5つの搬送。番号は各搬送の開始位置",
    "Map: usd/plan_colliders.json and isaac/layout.py; trajectory from /sim/triorb01/odom at 10 Hz": "地図: usd/plan_colliders.json, isaac/layout.py。軌跡: /sim/triorb01/odom（10 Hz）",
    "Train": "列車", "TriOrb BASE (494 mm, omnidirectional) + lift dolly 1.10 x 0.47 m, deck 115 mm + 60 mm stroke, towed on a 1.10 m bar + cage cart 1.00 x 0.80 x 1.70 m":
        "TriOrb BASE（494 mm、全方向移動）＋リフト台車 1.10×0.47 m（デッキ115 mm＋ストローク60 mm）を1.10 mの牽引バーで牽引＋カゴ車 1.00×0.80×1.70 m",
    "Scene": "シーン", "60 cage carts (storage, belt end, X-ray exit, unloading), roller infeed, X-ray tunnel, ULD build-up station; 56 static colliders":
        "カゴ車60台（保管場、ベルト末端、X線出口、荷下ろし場）、ローラー投入口、X線トンネル、ULD組み付け場。静的コライダー56個",
    "Control": "制御", "ROS 2 mission calls the TriOrb API emulator (wake-up, set_pos, align_pos, run_lifter, set_path); hitch lock/free and staff actions are simulation-only":
        "ROS 2のミッションがTriOrb APIエミュレータ（wakeup, set_pos, align_pos, run_lifter, set_path）を呼ぶ。連結のロック/解除と作業員の動作はシム専用",
    # 4 cycle
    "Transport cycle": "搬送サイクル",
    "Every transport calls the TriOrb API in the order of the designed cycle: wake up, go to the cart, align, lift, travel, lower":
        "全搬送が設計サイクルの順にTriOrb APIを呼んでいる：起動 → 台車へ移動 → 位置合わせ → 持ち上げ → 走行 → 降ろし",
    "API calls over the run: bars show how long each call was busy; 1 to 6 mark the designed cycle on the first transport":
        "走行中のAPI呼び出し。帯は各呼び出しの所要時間、1〜6は最初の搬送での設計サイクルの手順",
    "Design: Airport Cargo progress report 18 Nov 2026, p.9 (one transport cycle). Log: events.csv of the run": "設計: 空港貨物 進捗報告 2026年11月18日 p.9（1搬送サイクル）。記録: 走行の events.csv",
    "Wake up": "起動", "Go to cart": "台車へ移動", "Align under cart": "台車下で位置合わせ", "Lift": "持ち上げ", "Travel the route": "経路を走行", "Lower and report": "降ろして報告",
    "R4 after R1 and after R3 begins while the dolly is still under the emptied cart, so steps 2 and 3 are not needed there. "
    "Towing uses set_path with the hitch free; turns and short moves use set_pos with the hitch locked.":
        "R1後・R3後のR4は空台車の下にリフト台車が入ったまま始まるため手順2・3は不要。牽引は連結を解除して set_path、旋回と短い移動は連結をロックして set_pos。",
    # 5-9 transports
    "Transport {k} of {n}: {name}": "搬送 {k}/{n}: {name}",
    "R1: the loaded cart reaches the conveyor infeed {e} mm from its target after {n} in-place turns": "R1: 積載台車がその場旋回{n}回を経て、コンベア投入口に目標から{e} mmで到着",
    "R4: the emptied cart is lifted again without re-aligning and returned to the unloading area": "R4: 空になった台車を位置合わせなしで再び持ち上げ、荷下ろし場へ戻す",
    "R2: the cart from the X-ray exit crosses both halls and is parked in the free storage slot with 13 cm per side": "R2: X線出口の台車が2棟をまたいで走り、保管場の空き枠に片側13 cmの余裕で収まる",
    "R3: the flight cart leaves the storage row, passes the hall door and stops at the ULD station": "R3: 便別台車が保管列を出て棟の出入口を抜け、ULD組み付け場に停止",
    "R4: the empty cart comes back from the ULD station on the return lane to the unloading area": "R4: 空台車がULD組み付け場から帰り車線で荷下ろし場に戻る",
    "{role}  |  {t} s, {d} m, cart {c}": "{role}  ｜  {t} 秒, {d} m, 台車{c}",
    "Design values: 18/11 report p.7, p.9, p.13; 12/9 report p.10, p.11. Measured from the run log (odom, state, events)":
        "設計値: 11/18報告 p.7, p.9, p.13、12/9報告 p.10, p.11。測定: 走行記録（odom, state, events）",
    "Role": "役割", "Cycle order": "サイクル順",
    "started docked: lift, travel, lower": "連結済みで開始: 持ち上げ, 走行, 降ろし", "wake/go, align, lift, travel, lower": "起動/移動, 位置合わせ, 持ち上げ, 走行, 降ろし",
    "Speed, limit 0.65 m/s": "速度、上限 0.65 m/s", "{v} m/s, {vt} m/s towing": "{v} m/s、牽引時 {vt} m/s",
    "Stop at hand-over": "受け渡し点での停止", "{e} mm from the target": "目標から {e} mm",
    "Align under the cart": "台車下の位置合わせ", "{a} / {b} mm, {d}\u00b0": "{a} / {b} mm, {d}\u00b0", "stayed docked": "連結したまま",
    "Aisle width, 1.20 m": "通路幅 1.20 m", "swept {w} m, deviation {xt} mm": "掃引 {w} m、ずれ {xt} mm",
    "Margin 0.10 m": "余裕 0.10 m", "{g} cm to {o}": "{o}まで {g} cm",
    "Turning circle, 1.48 m": "旋回円 1.48 m", "{n} turn, {span} swept": "{n}回、掃引 {span}", "{n} turns, {span} swept": "{n}回、掃引 {span}",
    "Line-up room, 1.49 m": "位置合わせ助走 1.49 m", "{r} m in front of the cart": "台車手前 {r} m", "Checks": "照合",
    # videos
    "Video {k} of {n}: {name}": "動画 {k}/{n}: {name}",
    "Video: R1 takes the loaded cart from the unloading area to the conveyor infeed": "動画: R1 積載台車を荷下ろし場からコンベア投入口へ運ぶ",
    "Video: R4 returns the emptied cart to the unloading area": "動画: R4 空になった台車を荷下ろし場へ戻す",
    "Video: R2 fetches the screened cart and parks it in the free storage slot": "動画: R2 検査済みの台車を取りに行き、保管場の空き枠に置く",
    "Video: R3 takes the flight cart from storage to the ULD build-up station": "動画: R3 便別台車を保管場からULD組み付け場へ運ぶ",
    "Video: R4 returns the empty cart from the ULD station": "動画: R4 空台車をULD組み付け場から戻す",
    "3D replay of the recorded run, {s} s; the map at top right draws the TriOrb trajectory as it drives": "記録した走行の3D再生（{s}秒）。右上の地図にTriOrbの軌跡が描かれていく",
    "What to look for": "見どころ", "video": "動画", "event": "できごと",
    "drives to the cart": "台車へ向かう", "lines up and slides under the cart": "位置合わせして台車の下に入る", "lifts the cart 60 mm": "台車を60 mm持ち上げる",
    "tows the cart along the aisles": "台車を牽引して走る", "lowers the cart at the target": "目標位置で台車を降ろす",
    "Click the picture to play. Playback is 8x while driving and 3x while aligning and lifting; the bar at the bottom shows the run time and the API call in progress.":
        "画像をクリックすると再生。走行中は8倍速、位置合わせとリフト中は3倍速。下の帯は走行時間と実行中のAPI。",
    # 10 accuracy
    "Hand-over accuracy": "受け渡し精度",
    "Carts are set down {e0} to {e1} mm from their targets, and the dolly lines up under the cart within 4 mm": "台車は目標から{e0}〜{e1} mmに置かれ、リフト台車は台車下で4 mm以内に位置合わせできている",
    "Placement error of the cart centre at each drop-off point (left) and dolly-to-cart offset when the lift starts (right)":
        "各降ろし点での台車中心の置き位置誤差（左）と、持ち上げ開始時のリフト台車と台車のずれ（右）",
    "Design: 18/11 report p.7 (stops within millimetres at hand-over points). Emulated set_pos / align_pos stop tolerance: 10 mm, 0.5 degrees":
        "設計: 11/18報告 p.7（受け渡し点でmm単位で停止）。エミュレートした set_pos / align_pos の停止許容差: 10 mm, 0.5°",
    "placement error [mm]": "置き位置誤差 [mm]",
    "Transport colours as on the map. The 10 mm stop tolerance of the emulator sets the floor; the real robot's figure comes from the single-unit test.":
        "搬送の色は地図と同じ。エミュレータの停止許容差 10 mm が下限になる。実機の値は単体試験で得る。",
    "already under the cart": "連結したまま", "Alignment under the cart at lift": "持ち上げ時の台車下での位置合わせ",
    "transport": "搬送", "along cart": "台車進行方向", "across cart": "台車横方向", "yaw": "ヨー",
    "Both numbers are inside the 10 mm / 0.5 degree tolerance of the emulated align_pos, so the lift always starts with the deck centred under the cart floor.":
        "いずれもエミュレートした align_pos の許容差 10 mm / 0.5° 以内で、持ち上げは常にデッキが台車床の中央にある状態で始まる。",
    "The lift raises the cart by 60 mm (casters 35 mm off the floor) in about 3 s; lowering takes the same time.":
        "リフトは台車を 60 mm（キャスターは床から 35 mm）持ち上げるのに約3秒。降ろしも同じ時間。",
    # 11 speed
    "Speed and clearance": "速度と間隔",
    "Speed stays under the 0.65 m/s limit and the train keeps 26 cm or more from everything except at one junction": "速度は上限0.65 m/s以下。列車は1か所の交差点を除き、周囲から26 cm以上離れている",
    "TriOrb speed (1 s maxima) and smallest distance from the train to walls, equipment and other carts (1 s minima)":
        "TriOrbの速度（1秒ごとの最大）と、列車から壁・設備・他の台車までの最小距離（1秒ごとの最小）",
    "Design: 18/11 report p.7 (0.65 m/s), 12/9 report p.10 (1.20 m with cart), p.11 (0.10 m margin). Clearance computed from the logged poses and the scene geometry":
        "設計: 11/18報告 p.7（0.65 m/s）、12/9報告 p.10（台車込み 1.20 m）、p.11（余裕 0.10 m）。間隔は記録した姿勢とシーン形状から計算",
    "time from mission start [s]": "ミッション開始からの時間 [s]", "speed [m/s]": "速度 [m/s]", "smallest gap [m], capped at 3 m": "最小間隔 [m]（3 mで頭打ち）",
    "limit 0.65 m/s": "上限 0.65 m/s", "margin 0.10 m": "余裕 0.10 m",
    "Swept width {w} m with a cart (design 1.20 m)": "台車込みの掃引幅 {w} m（設計 1.20 m）",
    "Storage slot: {g} cm between carts, {h} cm per side": "保管枠: 台車間 {g} cm、片側 {h} cm", "Storage slot gap n/a": "保管枠の間隔: 該当なし",
    "Conveyor junction: {g} cm to the roller infeed while turning empty": "コンベア交差点: 空荷の旋回中にローラー投入口まで {g} cm",
    # 12 turning
    "Turning in place": "その場旋回",
    "Turning about the TriOrb sweeps a {d} m circle with a cart, 2.3 times the 1.48 m of the under-cart design": "TriOrb中心まわりの旋回は台車込みで直径{d} mを掃く。台車下潜り込み案の1.48 mの2.3倍",
    "Design circles from the 9 Dec report next to the swept circle measured on the first loaded turn of R1": "12/9報告の設計円と、R1の最初の積載旋回で測定した掃引円",
    "Design: 12/9 report p.11 (1.48 m under-cart, 2.75 m front-fork, 0.10 m margin, 3 x 3 m square). Measured: cart corner positions from the run log":
        "設計: 12/9報告 p.11（台車下 1.48 m、前フォーク 2.75 m、余裕 0.10 m、3×3 m枠）。測定: 走行記録の台車の角の位置",
    "Why: ": "理由: ",
    "the cart centre sits 1.10 m behind the pivot, so its far corner sweeps a {r} m radius. All {n} turns of the run happen at aisle intersections, where this fits; in a plain 3 m aisle it does not. ":
        "台車の中心が旋回中心の1.10 m後ろにあるため、台車の遠い角は半径{r} mを掃く。今回の{n}回の旋回はすべて通路の交差点で行われ、そこでは収まるが、幅3 mの通路の途中では収まらない。",
    "Pivoting about the middle of the train instead would give about {m} m (geometry, not yet simulated).": "列車の中央まわりに旋回すれば約{m} m（幾何計算、未シミュレーション）。",
    # 13 line-up
    "Lining up for pick-up": "持ち上げ前の位置合わせ",
    "Lining up and sliding under the cart takes {l0} to {l1} m of straight run, twice the 1.49 m of the under-cart design": "位置合わせして台車下に入るまでに直進{l0}〜{l1} mが必要。台車下潜り込み案1.49 mの2倍",
    "Design values from the 9 Dec report next to the measured approach of R1 (align_pos starts 2.30 m before the dock point)": "12/9報告の設計値と、R1で測定した進入（align_pos は連結点の2.30 m手前から開始）",
    "Design: 12/9 report p.12 (1.49 m under-cart, 2.22 m front-fork). Measured: robot pose at the align_pos call and the cart pose, all three pick-ups":
        "設計: 12/9報告 p.12（台車下 1.49 m、前フォーク 2.22 m）。測定: align_pos 呼び出し時のロボット姿勢と台車姿勢（3回の持ち上げ）",
    "the docked train is {L} m long from the robot's rear to the far edge of the cart, so even a zero-length approach cannot reach 1.49 m. "
    "The 2.30 m pre-dock run is a parameter and can be shortened towards that length; the spots in this layout have the room.":
        "連結した列車はロボット後端から台車奥端まで{L} mあり、助走ゼロでも1.49 mには収まらない。2.30 mの助走はパラメータで、この長さに向けて短縮できる。今回のレイアウトの各地点にはその余地がある。",
    # 14 table
    "Specification check": "仕様照合",
    "{ok} of {n} specification items are met in simulation; the three misses all come from the length of the towed train": "{n}項目中{ok}項目をシミュレーションで満たした。未達の3項目はいずれも牽引列車の長さに起因",
    "Sources: Airport Cargo progress report 18 Nov 2026 (PDF) and progress report 9 Dec 2026 (PPT), Group D": "出典: 空港貨物 進捗報告 2026年11月18日（PDF）、2026年12月9日（PPT）、グループD",
    "design item and source": "設計項目と出典", "measured in simulation": "シミュレーションでの測定値",
    # 15 next steps
    "Next steps": "次の一手", "Four follow-ups would close the gaps the run exposed": "走行で見つかった差を埋める4つのフォローアップ",
    "In order of effect on the design decision": "設計判断への影響が大きい順",
    "Turning policy": "旋回方式", "Decide whether turning only at the four intersections is acceptable, or add a pivot about the train's middle (about {m} m) and simulate it.":
        "交差点4か所だけで旋回する運用で良いか判断する。または列車中央まわりの旋回（約{m} m）を追加してシミュレーションする。",
    "Shorter approach": "助走の短縮", "Shorten the 2.30 m pre-dock run towards the {L} m train length and re-check the align errors.": "2.30 mの助走を列車長{L} mに向けて短縮し、位置合わせ誤差を再確認する。",
    "Conveyor junction": "コンベア交差点", "Move the turn point or turn before the roller infeed so the empty train keeps the 0.10 m margin (now {g} cm).":
        "旋回点を移すかローラー投入口の手前で旋回し、空荷の列車でも0.10 mの余裕を保つ（現状 {g} cm）。",
    "Real-robot numbers": "実機の数値", "Repeat the cycle on the single-unit test with the real TriOrb API and compare align_pos accuracy, lift time and speed with these figures.":
        "単体試験で実機のTriOrb APIで同じサイクルを行い、align_pos の精度・リフト時間・速度をこの数値と比べる。",
    "Not in scope of this check: ULD handling, picking and moving parcels between cart and conveyor, and the cart-clearance / 32 mm drive-height item of the 9 Dec report, "
    "which needs the real cart and dolly.":
        "今回の対象外: ULDの取り扱い、台車とコンベア間の荷物の移し替え、12/9報告の床下すき間／走行高さ32 mmの項目（実機の台車とリフト台車が必要）。",
}


def _(s):
    return JA.get(s, s) if LANG == "ja" else s


def set_lang(lang):
    global LANG, HEAD, BODY, HEAD_BOLD
    LANG = lang
    if lang == "ja":
        HEAD, BODY, HEAD_BOLD = "BIZ UDPGothic", "BIZ UDPGothic", True


def rgb(name):
    return RGBColor.from_string(C.get(name, name))


# ---- primitives -------------------------------------------------------------------------
def text(slide, x, y, w, h, lines, size=14, bold=False, color="ink", font=None, align=PP_ALIGN.LEFT,
         anchor=MSO_ANCHOR.TOP, spacing=None, after=None, bullets=False, margin=0.0):
    font = font or BODY
    if font == HEAD and HEAD_BOLD:
        bold = True
    tb = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    tf = tb.text_frame
    tf.word_wrap = True
    tf.vertical_anchor = anchor
    for mname in ("margin_left", "margin_right", "margin_top", "margin_bottom"):
        setattr(tf, mname, Inches(margin))
    if not isinstance(lines, list):
        lines = [lines]
    for i, line in enumerate(lines):
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        runs = line if isinstance(line, list) else ([line] if isinstance(line, tuple) else [(str(line), {})])
        for rt, ro in runs:
            r = p.add_run()
            r.text = str(rt)
            f = r.font
            f.name = ro.get("font", font)
            f.size = Pt(ro.get("size", size))
            f.bold = ro.get("bold", bold)
            f.italic = ro.get("italic", False)
            f.color.rgb = rgb(ro.get("color", color))
        p.alignment = align
        if spacing:
            p.line_spacing = spacing
        if after is not None:
            p.space_after = Pt(after)
        if bullets:
            pPr = p._p.get_or_add_pPr()
            pPr.set("marL", str(int(Inches(0.2))))
            pPr.set("indent", str(-int(Inches(0.2))))
            bu = pPr.makeelement(qn("a:buChar"), {"char": "\u2022"})
            pPr.append(bu)
    return tb


def panel(slide, x, y, w, h, fill="white", line="border", rounded=False, width=0.75):
    shp = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE if rounded else MSO_SHAPE.RECTANGLE, Inches(x), Inches(y), Inches(w), Inches(h))
    shp.fill.solid()
    shp.fill.fore_color.rgb = rgb(fill)
    if line:
        shp.line.color.rgb = rgb(line)
        shp.line.width = Pt(width)
    else:
        shp.line.fill.background()
    shp.shadow.inherit = False
    if rounded:
        shp.adjustments[0] = 0.10
    shp.text_frame.text = ""
    return shp


def picture(slide, path, x, y, w=None, h=None):
    kw = {}
    if w:
        kw["width"] = Inches(w)
    if h:
        kw["height"] = Inches(h)
    return slide.shapes.add_picture(path, Inches(x), Inches(y), **kw)


def chip(slide, x, y, w, h, verdict, label, size=12):
    ch, col, bg = MARK[verdict]
    panel(slide, x, y, w, h, fill=bg, line=None, rounded=True)
    text(slide, x + 0.12, y, 0.35, h, ch, size=size + 2, bold=True, color=col, anchor=MSO_ANCHOR.MIDDLE)
    text(slide, x + 0.48, y, w - 0.55, h, label, size=size, color=col, bold=True, anchor=MSO_ANCHOR.MIDDLE)


def tile(slide, x, y, w, h, number, label, color="teal"):
    panel(slide, x, y, w, h, fill="white", line="border")
    text(slide, x + 0.25, y + 0.22, w - 0.5, h * 0.52, number, size=36 if LANG == "en" else 30, bold=False, color=color, font=HEAD, anchor=MSO_ANCHOR.MIDDLE)
    text(slide, x + 0.25, y + h * 0.56, w - 0.5, h * 0.4, label, size=12, color="sub", spacing=1.05)


def set_table_plain(shape):
    tbl = shape._element.graphic.graphicData.tbl
    sid = tbl.tblPr.find(qn("a:tableStyleId"))
    if sid is None:
        sid = tbl.tblPr.makeelement(qn("a:tableStyleId"), {})
        tbl.tblPr.append(sid)
    sid.text = "{2D5ABB26-0587-4C30-8999-92F81FD0307C}"      # No Style, No Grid
    shape.table.first_row = False
    shape.table.horz_banding = False


def cell_borders(cell, color="grid", sides=("B",), width_pt=0.75):
    tcPr = cell._tc.get_or_add_tcPr()
    order = ["L", "R", "T", "B"]
    for side in sorted(sides, key=order.index):
        ln = tcPr.makeelement(qn(f"a:ln{side}"), {"w": str(int(Pt(width_pt))), "cap": "flat", "cmpd": "sng", "algn": "ctr"})
        sf = ln.makeelement(qn("a:solidFill"), {})
        sf.append(sf.makeelement(qn("a:srgbClr"), {"val": C.get(color, color)}))
        ln.append(sf)
        ln.append(ln.makeelement(qn("a:prstDash"), {"val": "solid"}))
        # borders go before any fill element, in L R T B order
        pos = sum(1 for e in tcPr if e.tag in (qn("a:lnL"), qn("a:lnR"), qn("a:lnT"), qn("a:lnB")) and order.index(e.tag[-1]) < order.index(side))
        tcPr.insert(pos, ln)


def cell_text(cell, runs, size=11, color="ink", bold=False, align=PP_ALIGN.LEFT, font=None):
    font = font or BODY
    tf = cell.text_frame
    tf.word_wrap = True
    p = tf.paragraphs[0]
    for r0 in list(p.runs):
        r0._r.getparent().remove(r0._r)
    if isinstance(runs, tuple):
        runs = [runs]
    elif not isinstance(runs, list):
        runs = [(str(runs), {})]
    for rt, ro in runs:
        r = p.add_run()
        r.text = str(rt)
        r.font.name = ro.get("font", font)
        r.font.size = Pt(ro.get("size", size))
        r.font.bold = ro.get("bold", bold)
        r.font.color.rgb = rgb(ro.get("color", color))
    p.alignment = align
    cell.margin_left = Inches(0.06)
    cell.margin_right = Inches(0.06)
    cell.margin_top = Inches(0.03)
    cell.margin_bottom = Inches(0.03)
    cell.vertical_anchor = MSO_ANCHOR.MIDDLE
    cell.fill.background()


def table(slide, x, y, widths, rows, row_h=0.4, size=11, header=None):
    n = len(rows) + (1 if header else 0)
    shape = slide.shapes.add_table(n, len(widths), Inches(x), Inches(y), Inches(sum(widths)), Inches(row_h * n))
    set_table_plain(shape)
    t = shape.table
    for j, w in enumerate(widths):
        t.columns[j].width = Inches(w)
    r0 = 0
    if header:
        t.rows[0].height = Inches(row_h)
        for j, htxt in enumerate(header):
            cell_text(t.cell(0, j), htxt, size=size, color="sub", bold=True)
            cell_borders(t.cell(0, j), color="border", sides=("B",), width_pt=1.0)
        r0 = 1
    for i, row in enumerate(rows):
        t.rows[r0 + i].height = Inches(row_h)
        for j, val in enumerate(row):
            cell_text(t.cell(r0 + i, j), val, size=size)
            if r0 + i < n - 1:
                cell_borders(t.cell(r0 + i, j), color="grid", sides=("B",))
    return shape


def frame(prs, section, title, subtitle=None, source=None):
    s = prs.slides.add_slide(prs.slide_layouts[6])
    text(s, 3.6, 0.2, 6.13, 0.38, section, size=13, color="sub", font=HEAD, align=PP_ALIGN.CENTER)
    text(s, 0.71, 0.58, 11.92, 1.02, title, size=27 if LANG == "en" else 25, color="title", font=HEAD, anchor=MSO_ANCHOR.BOTTOM, spacing=1.0)
    if subtitle:
        text(s, 0.71, 1.66, 11.92, 0.4, subtitle, size=15 if LANG == "en" else 14, color="sub")
    text(s, 12.0, 7.0, 1.0, 0.32, str(len(prs.slides)), size=11, color="sub", align=PP_ALIGN.RIGHT)
    if source:
        text(s, 0.71, 7.0, 11.0, 0.32, source, size=9.5, color="sub")
    return s


# ---- charts -----------------------------------------------------------------------------
def style_axes(chart, x_title, y_title, ymin, ymax, yunit, xmax):
    chart.font.size = Pt(9)
    chart.font.name = BODY
    chart.font.color.rgb = rgb("ink2")
    va, ca = chart.value_axis, chart.category_axis
    for ax, ttl in ((ca, x_title), (va, y_title)):
        ax.has_title = True
        ax.axis_title.text_frame.text = ttl
        r = ax.axis_title.text_frame.paragraphs[0].runs[0]
        r.font.size = Pt(9)
        r.font.bold = False
        r.font.name = BODY
        r.font.color.rgb = rgb("ink2")
        ax.tick_labels.font.size = Pt(9)
        ax.tick_labels.font.color.rgb = rgb("ink2")
        ax.format.line.color.rgb = rgb("C2C2C2")
    va.minimum_scale, va.maximum_scale, va.major_unit = ymin, ymax, yunit
    va.has_major_gridlines = True
    va.major_gridlines.format.line.color.rgb = rgb("grid")
    va.major_gridlines.format.line.width = Pt(0.5)
    ca.has_major_gridlines = False
    ca.minimum_scale, ca.maximum_scale = 0, xmax


def xy_chart(slide, x, y, w, h, series, x_title, y_title, ymin, ymax, yunit, xmax, legend=True):
    cd = XyChartData()
    for name, pts, _s in series:
        s = cd.add_series(name)
        for px, py in pts:
            s.add_data_point(px, py)
    gf = slide.shapes.add_chart(XL_CHART_TYPE.XY_SCATTER_LINES_NO_MARKERS, Inches(x), Inches(y), Inches(w), Inches(h), cd)
    ch = gf.chart
    ch.has_title = False
    for ser, (_n, _p, style) in zip(ch.plots[0].series, series):
        ser.smooth = False
        ser.marker.style = XL_MARKER_STYLE.NONE
        ser.format.line.color.rgb = rgb(style["color"])
        ser.format.line.width = Pt(style.get("width", 1.5))
        if style.get("dash"):
            ser.format.line.dash_style = style["dash"]
    style_axes(ch, x_title, y_title, ymin, ymax, yunit, xmax)
    ch.has_legend = legend
    if legend:
        ch.legend.position = XL_LEGEND_POSITION.BOTTOM
        ch.legend.include_in_layout = False
        ch.legend.font.size = Pt(9)
        ch.legend.font.name = BODY
        ch.legend.font.color.rgb = rgb("ink")
    return ch


def bar_chart(slide, x, y, w, h, cats, vals, colors, y_title, ymax, yunit, fmt='0'):
    cd = CategoryChartData()
    cd.categories = cats
    cd.add_series(y_title, vals)
    gf = slide.shapes.add_chart(XL_CHART_TYPE.COLUMN_CLUSTERED, Inches(x), Inches(y), Inches(w), Inches(h), cd)
    ch = gf.chart
    ch.has_title = False
    ch.has_legend = False
    ch.font.size = Pt(10)
    ch.font.name = BODY
    ch.font.color.rgb = rgb("ink2")
    plot = ch.plots[0]
    plot.gap_width = 70
    plot.has_data_labels = True
    dl = plot.data_labels
    dl.number_format = fmt
    dl.number_format_is_linked = False
    dl.position = XL_LABEL_POSITION.OUTSIDE_END
    dl.font.size = Pt(11)
    dl.font.color.rgb = rgb("ink")
    ser = plot.series[0]
    for i, col in enumerate(colors):
        pt = ser.points[i]
        pt.format.fill.solid()
        pt.format.fill.fore_color.rgb = rgb(col)
    va, ca = ch.value_axis, ch.category_axis
    va.minimum_scale, va.maximum_scale, va.major_unit = 0, ymax, yunit
    va.has_major_gridlines = True
    va.major_gridlines.format.line.color.rgb = rgb("grid")
    va.major_gridlines.format.line.width = Pt(0.5)
    va.tick_labels.font.size = Pt(10)
    va.tick_labels.font.color.rgb = rgb("ink2")
    va.format.line.fill.background()
    va.has_title = True
    va.axis_title.text_frame.text = y_title
    r = va.axis_title.text_frame.paragraphs[0].runs[0]
    r.font.size = Pt(10)
    r.font.bold = False
    r.font.name = BODY
    r.font.color.rgb = rgb("ink2")
    ca.tick_labels.font.size = Pt(10)
    ca.tick_labels.font.color.rgb = rgb("ink")
    ca.format.line.color.rgb = rgb("C2C2C2")
    ca.has_major_gridlines = False
    return ch


# ---- content ----------------------------------------------------------------------------
def span_txt(p):
    lo, hi = min(2 * sp["radius"] for sp in p["spins"]), max(2 * sp["radius"] for sp in p["spins"])
    return _("{lo} m").format(lo=f"{lo:.1f}") if f"{lo:.1f}" == f"{hi:.1f}" else _("{lo} to {hi} m").format(lo=f"{lo:.1f}", hi=f"{hi:.1f}")


def fmt_role(p):
    return f"{_(SPOT.get(p['pick_spot'], p['pick_spot']))} \u2192 {_(SPOT.get(p['drop']['spot'], p['drop']['spot']))}"


VIDEO_TITLES = {1: "Video: R1 takes the loaded cart from the unloading area to the conveyor infeed",
                2: "Video: R4 returns the emptied cart to the unloading area",
                3: "Video: R2 fetches the screened cart and parks it in the free storage slot",
                4: "Video: R3 takes the flight cart from storage to the ULD build-up station",
                5: "Video: R4 returns the empty cart from the ULD station"}


def video_moments(no, log_dir, replay_json):
    """(seconds into the video, text) for the key events of one transport."""
    meta = json.load(open(replay_json))
    ts = [f["t"] for f in meta["frames"]]

    def at(t):
        return next((i for i, v in enumerate(ts) if v >= t), len(ts) - 1) / meta["fps"]

    evs = []
    with open(os.path.join(log_dir, "events.csv"), newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            if r["t_sim"] and int(r["phase_no"]) == no:
                evs.append((float(r["t_sim"]), r["event"], r["detail"]))
    out = []
    align = next((t for t, e, _d in evs if e == "api:align_pos"), None)
    up = next(t for t, e, d in evs if e == "api:run_lifter" and d == "up")
    down = next(t for t, e, d in evs if e == "api:run_lifter" and d == "down")
    tow = next(t for t, e, _d in evs if e == "pick")
    if align:
        out += [(0.0, "drives to the cart"), (at(align), "lines up and slides under the cart")]
    out += [(at(up), "lifts the cart 60 mm"), (at(tow), "tows the cart along the aisles"), (at(down), "lowers the cart at the target")]
    return out, len(ts) / meta["fps"]


def video_slide(prs, p, n, video_dir, log_dir, replay_dir):
    k = p["no"]
    mom, dur = video_moments(k, log_dir, os.path.join(replay_dir, f"R{k}.json"))
    s = frame(prs, _("Video {k} of {n}: {name}").format(k=k, n=n, name=_(p["name"])), _(VIDEO_TITLES[k]),
              _("3D replay of the recorded run, {s} s; the map at top right draws the TriOrb trajectory as it drives").format(s=f"{dur:.0f}"))
    stem = os.path.join(video_dir, f"{k:02d}_{p['label']}")
    s.shapes.add_movie(stem + ".mp4", Inches(0.71), Inches(2.15), Inches(8.4), Inches(4.725), poster_frame_image=stem + ".png", mime_type="video/mp4")
    text(s, 9.4, 2.15, 3.3, 0.35, _("What to look for"), size=14, bold=True, color="navy")
    rows = [[f"{int(t) // 60}:{int(t) % 60:02d}", _(lab)] for t, lab in mom]
    table(s, 9.4, 2.55, [0.65, 2.65], rows, row_h=0.42, size=11 if LANG == "en" else 10.5, header=[_("video"), _("event")])
    text(s, 9.4, 5.75, 3.3, 1.1, _("Click the picture to play. Playback is 8x while driving and 3x while aligning and lifting; the bar at the bottom shows the run time and the API call in progress."),
         size=10.5 if LANG == "en" else 10, color="sub", spacing=1.05)


def build(fig_dir, out_path, video_dir=None, log_dir=None, replay_dir=None):
    M = json.load(open(os.path.join(fig_dir, "metrics.json"), encoding="utf-8"))
    S = json.load(open(os.path.join(fig_dir, "series.json"), encoding="utf-8"))
    P = M["phases"]
    img = lambda n: os.path.join(fig_dir, n)  # noqa: E731
    photo = os.path.join(ROOT, "docs", "images", "flow", "03_lowered_at_storage.png")
    run_id = os.path.basename(M["log_dir"])
    date_txt = M["run_info"]["started"][:10]

    vmax_all = max(p["vmax"] for p in P)
    vmax_tow = max(p["vmax_loaded"] for p in P if p["vmax_loaded"])
    err_max = max(p["drop"]["error_mm"] for p in P)
    err_min = min(p["drop"]["error_mm"] for p in P)
    spin_d = [2 * s["radius"] for p in P for s in p["spins"]]
    spin_d_max, spin_d_min = max(spin_d), min(spin_d)
    n_spins = len(spin_d)
    lineups = [p["lineup"]["room"] for p in P if p["lineup"]]
    gap_min = min(p["clearance_min"] for p in P)
    gap_p = min(P, key=lambda p: p["clearance_min"])
    gaps_other = sorted(p["clearance_min"] for p in P if p is not gap_p)
    xt = max(max(p["cross_track_loaded"], p["cross_track_empty"]) for p in P)
    swept_w = M["train"]["cart"][1] + 2 * max(p["cross_track_loaded"] for p in P)
    length_docked = M["train"]["length_docked"]
    mid_d = 2 * M["train"]["spin_radius_midpoint"]
    total_min = M["total_s"] / 60
    storage_gap = next((p["clearance_min"] for p in P if p["clearance_obstacle"].startswith(("cart", "台車"))), None)
    f2 = lambda v: f"{v:.2f}"  # noqa: E731
    f1 = lambda v: f"{v:.1f}"  # noqa: E731
    f0 = lambda v: f"{v:.0f}"  # noqa: E731

    # the spec-vs-result table, shared by the executive summary and the summary slide
    SUMMARY = [
        ("ok", _("Transport cycle: 6 API steps in order"), _("18/11 p.9"),
         _("all 5 transports: wake-up, set_pos, align_pos, lifter up, set_path, lifter down; R4 starts docked, so steps 2-3 are skipped")),
        ("ok", _("Robot roles R1 to R4"), _("18/11 p.13"), _("R1, R2, R3 and R4 (twice) run between the specified zones; nothing else is moved by the robot")),
        ("ok", _("Max speed 0.65 m/s"), _("18/11 p.7"), _("{v} m/s empty, {vt} m/s towing a cart").format(v=f2(vmax_all), vt=f2(vmax_tow))),
        ("ok", _("Stops within millimetres at hand-over"), _("18/11 p.7"),
         _("{e0} to {e1} mm from the target (emulated set_pos stops at a 10 mm tolerance)").format(e0=f0(err_min), e1=f0(err_max))),
        ("ok", _("Aisle width with cart: 1.20 m"), _("12/9 p.10"),
         _("swept width {w} m (cart 0.80 m across the aisle + {xt} mm path deviation)").format(w=f2(swept_w), xt=f0(1000 * xt))),
        ("warn", _("0.10 m margin on all sides"), _("12/9 p.11"),
         _("{g1} m or more everywhere except {g} m to the roller infeed when the empty train turns at the conveyor junction").format(g1=f2(gaps_other[0]), g=f2(gap_min))),
        ("bad", _("Turn in place inside a 1.48 m circle"), _("12/9 p.11"),
         _("{s0} to {s1} m swept diameter ({s2} m with margin): wider than a 3 m aisle, so turns only at intersections").format(
             s0=f2(spin_d_min), s1=f2(spin_d_max), s2=f2(spin_d_max + 0.2))),
        ("bad", _("Line-up room in front of the cart: 1.49 m"), _("12/9 p.12"),
         _("{l0} to {l1} m from the robot's rear to the far edge of the cart").format(l0=f2(min(lineups)), l1=f2(max(lineups)))),
        ("bad", _("Total length with cart: 0.80 m"), _("12/9 p.14"), _("{L} m docked train (robot + 1.10 m tow bar + cart)").format(L=f2(length_docked))),
        ("na", _("Cart clearance, 32 mm drive height"), _("12/9 p.14"), _("not tested: the model assumes a 140 mm cart floor, 115 mm deck and 60 mm stroke")),
        ("ok", _("No collisions, other carts untouched"), _("sim check"), _("0 mm displacement of the {n} other carts; route sweep check OK").format(n=M['other_cart_count'])),
    ]
    counts = {k: sum(1 for r in SUMMARY if r[0] == k) for k in MARK}

    prs = Presentation()
    prs.slide_width, prs.slide_height = Inches(13.333), Inches(7.5)

    # 1 title -------------------------------------------------------------------------
    s = prs.slides.add_slide(prs.slide_layouts[6])
    text(s, 1.0, 0.7, 11.3, 0.4, _("Airport Cargo Handling  |  Simulation check"), size=16, color="sub", font=HEAD)
    text(s, 1.0, 1.9, 11.3, 1.6, _("A-method transport flow: simulation vs. design specification"), size=40 if LANG == "en" else 36, color="title", font=HEAD, spacing=1.0)
    text(s, 1.0, 3.7, 11.3, 0.9, _("TriOrb BASE with a lift dolly (all-wheel lift towing) running the four robot roles of the progress reports in the airport cargo warehouse model, "
                                   "checked against the dimensions, speeds and API cycle in the reports of 18 Nov and 9 Dec 2026"),
         size=17 if LANG == "en" else 15, color="sub", spacing=1.1)
    for i, (num, lab) in enumerate(((_("{n} transports").format(n=len(P)), _("R1, R4, R2, R3, R4 in one run")),
                                    (_("{d} m / {m} min").format(d=f0(M['dist_total']), m=f0(total_min)), _("driven in simulated time")),
                                    (_("Isaac Sim + ROS 2"), _("physics, TriOrb API emulator, logged at 10 Hz")))):
        x = 1.0 + i * 3.85
        panel(s, x, 5.0, 3.55, 1.25, fill="panel", line=None, rounded=True)
        text(s, x + 0.25, 5.1, 3.1, 0.6, num, size=22 if LANG == "en" else 19, color="navy", font=HEAD, anchor=MSO_ANCHOR.MIDDLE)
        text(s, x + 0.25, 5.68, 3.1, 0.5, lab, size=12 if LANG == "en" else 11, color="sub")
    text(s, 1.0, 6.6, 11.3, 0.4, _("{date}  |  run {run}  |  figures: scripts/plot_flow.py").format(date=date_txt, run=run_id), size=11, color="sub")

    # 2 executive summary ------------------------------------------------------------------
    s = frame(prs, _("Executive summary"), _("The A-method train completes the whole flow; turning and line-up need more room than the under-cart design assumed"),
              _("{ok} of {n} checks met, {warn} partly met, {bad} not met, {na} not tested, from one logged run of all five transports").format(
                  ok=counts['ok'], n=len(SUMMARY), warn=counts['warn'], bad=counts['bad'], na=counts['na']))
    tiles = [(_("{n} of {n}").format(n=len(P)), _("transports completed in the designed order, 0 collisions, other carts untouched"), "teal"),
             (_("{v} m/s").format(v=f2(vmax_all)), _("top speed, below the 0.65 m/s limit ({vt} m/s while towing)").format(vt=f2(vmax_tow)), "teal"),
             (_("\u2264 {e} mm").format(e=f0(err_max)), _("placement error at the five hand-over points"), "teal"),
             (_("{d} m").format(d=f1(spin_d_max)), _("swept circle when turning with a cart, against 1.48 m in the under-cart design"), "rose")]
    for i, (num, lab, col) in enumerate(tiles):
        tile(s, 0.71 + (i % 2) * 3.05, 2.25 + (i // 2) * 2.25, 2.85, 2.05, num, lab, color=col)
    text(s, 7.0, 2.2, 5.6, 0.4, _("Checks against the two reports"), size=14, bold=True, color="navy")
    rows = []
    for v, item, src, _m in SUMMARY:
        ch, col, _bg = MARK[v]
        rows.append([(ch, {"color": col, "bold": True, "size": 13}), item, (src, {"color": "sub", "size": 10})])
    table(s, 7.0, 2.65, [0.4, 4.15, 1.05], rows, row_h=0.37, size=11.5 if LANG == "en" else 11)

    # 3 what was simulated ----------------------------------------------------------------
    s = frame(prs, _("Set-up"), _("One TriOrb pushes a lift dolly under the cage cart, lifts it 60 mm and tows it along the warehouse aisles"),
              _("Plan of the recorded run with the five transports; numbers mark where each one starts"),
              source=_("Map: usd/plan_colliders.json and isaac/layout.py; trajectory from /sim/triorb01/odom at 10 Hz"))
    picture(s, img("00_overview.png"), 0.6, 2.15, w=5.55)
    picture(s, photo, 6.55, 2.15, w=6.1)
    facts = [(_("Train"), _("TriOrb BASE (494 mm, omnidirectional) + lift dolly 1.10 x 0.47 m, deck 115 mm + 60 mm stroke, towed on a 1.10 m bar + cage cart 1.00 x 0.80 x 1.70 m")),
             (_("Scene"), _("60 cage carts (storage, belt end, X-ray exit, unloading), roller infeed, X-ray tunnel, ULD build-up station; 56 static colliders")),
             (_("Control"), _("ROS 2 mission calls the TriOrb API emulator (wake-up, set_pos, align_pos, run_lifter, set_path); hitch lock/free and staff actions are simulation-only"))]
    for i, (h, b) in enumerate(facts):
        x = 6.55 + i * 2.08
        text(s, x, 5.7, 1.95, 0.3, h, size=12, bold=True, color="navy")
        text(s, x, 6.0, 1.95, 1.0, b, size=10 if LANG == "en" else 9, color="ink", spacing=1.05)

    # 4 cycle ------------------------------------------------------------------------------
    s = frame(prs, _("Transport cycle"), _("Every transport calls the TriOrb API in the order of the designed cycle: wake up, go to the cart, align, lift, travel, lower"),
              _("API calls over the run: bars show how long each call was busy; 1 to 6 mark the designed cycle on the first transport"),
              source=_("Design: Airport Cargo progress report 18 Nov 2026, p.9 (one transport cycle). Log: events.csv of the run"))
    picture(s, img("06_api_timeline.png"), 0.71, 2.15, w=11.9)
    steps = [("1", _("Wake up"), "/drive/wakeup"), ("2", _("Go to cart"), "/srv/drive/set_pos"), ("3", _("Align under cart"), "/drive/align_pos"),
             ("4", _("Lift"), "/drive/run_lifter up"), ("5", _("Travel the route"), "/action/drive/set_path"), ("6", _("Lower and report"), "/drive/run_lifter down")]
    for i, (n, name, api) in enumerate(steps):
        x = 0.71 + i * 1.99
        panel(s, x, 5.85, 1.88, 0.72, fill="goodbg", line=None, rounded=True)
        text(s, x + 0.1, 5.85, 0.35, 0.72, n, size=16, bold=True, color="good", font=HEAD, anchor=MSO_ANCHOR.MIDDLE)
        text(s, x + 0.45, 5.9, 1.4, 0.35, name, size=11, bold=True, color="good")
        text(s, x + 0.45, 6.2, 1.42, 0.33, api, size=9 if LANG == "en" else 8, color="good")
    text(s, 0.71, 6.62, 11.9, 0.36, _("R4 after R1 and after R3 begins while the dolly is still under the emptied cart, so steps 2 and 3 are not needed there. "
                                      "Towing uses set_path with the hitch free; turns and short moves use set_pos with the hitch locked."), size=11 if LANG == "en" else 10.5, color="sub")

    # 5-9 transports -----------------------------------------------------------------------
    titles = {2: "R4: the emptied cart is lifted again without re-aligning and returned to the unloading area",
              3: "R2: the cart from the X-ray exit crosses both halls and is parked in the free storage slot with 13 cm per side",
              4: "R3: the flight cart leaves the storage row, passes the hall door and stops at the ULD station",
              5: "R4: the empty cart comes back from the ULD station on the return lane to the unloading area"}
    for p in P:
        k = p["no"]
        role = p["label"]
        if k == 1:
            t_title = _("R1: the loaded cart reaches the conveyor infeed {e} mm from its target after {n} in-place turns").format(e=f0(p['drop']['error_mm']), n=len(p['spins']))
        else:
            t_title = _(titles[k])
        s = frame(prs, _("Transport {k} of {n}: {name}").format(k=k, n=len(P), name=_(p['name'])), t_title,
                  _("{role}  |  {t} s, {d} m, cart {c}").format(role=fmt_role(p), t=f0(p['duration']), d=f1(p['dist']), c=p['pick']['cart']),
                  source=_("Design values: 18/11 report p.7, p.9, p.13; 12/9 report p.10, p.11. Measured from the run log (odom, state, events)"))
        picture(s, img(f"{k:02d}_{role}.png"), 0.55, 2.15, w=7.25)
        off = p["pick"].get("dolly_cart_offset") or {}
        gap_ok = "ok" if p["clearance_min"] >= 0.10 else "bad"
        cyc = _("started docked: lift, travel, lower") if p["cycle_detail"]["docked_at_start"] else _("wake/go, align, lift, travel, lower")
        n_turn = len(p['spins'])
        checks = [
            ("ok", _("Role"), _(ROLE_SPEC[role])),
            ("ok" if p["cycle_ok"] else "bad", _("Cycle order"), cyc),
            ("ok" if p["vmax"] <= 0.65 else "bad", _("Speed, limit 0.65 m/s"),
             _("{v} m/s, {vt} m/s towing").format(v=f2(p['vmax']), vt=f2(p['vmax_loaded'])) if p["vmax_loaded"] else _("{v} m/s").format(v=f2(p['vmax']))),
            ("ok", _("Stop at hand-over"), _("{e} mm from the target").format(e=f0(p['drop']['error_mm']))),
            ("ok", _("Align under the cart"), _("{a} / {b} mm, {d}\u00b0").format(a=f0(abs(off['lon_mm'])), b=f0(abs(off['lat_mm'])), d=f1(abs(off['yaw_deg'])))
             if off and not p["cycle_detail"]["docked_at_start"] else _("stayed docked")),
            ("ok", _("Aisle width, 1.20 m"), _("swept {w} m, deviation {xt} mm").format(w=f2(0.80 + 2 * p['cross_track_loaded']),
                                                                                   xt=f0(1000 * max(p['cross_track_loaded'], p['cross_track_empty'])))),
            (gap_ok, _("Margin 0.10 m"), _("{g} cm to {o}").format(g=f0(100 * p['clearance_min']), o=p['clearance_obstacle'])),
            ("bad", _("Turning circle, 1.48 m"), _("{n} turn, {span} swept" if n_turn == 1 else "{n} turns, {span} swept").format(n=n_turn, span=span_txt(p))),
        ]
        if p["lineup"]:
            checks.append(("bad", _("Line-up room, 1.49 m"), _("{r} m in front of the cart").format(r=f2(p['lineup']['room']))))
        rows = []
        for v, item, val in checks:
            ch, col, _bg = MARK[v]
            rows.append([(ch, {"color": col, "bold": True, "size": 13}), (item, {"color": "sub"}), val])
        text(s, 8.05, 2.15, 4.7, 0.35, _("Checks"), size=14, bold=True, color="navy")
        table(s, 8.05, 2.55, [0.4, 1.85, 2.5], rows, row_h=0.43, size=10.5 if LANG == "en" else 10)

        if video_dir:
            video_slide(prs, p, len(P), video_dir, log_dir, replay_dir)

    # 10 accuracy --------------------------------------------------------------------------
    s = frame(prs, _("Hand-over accuracy"), _("Carts are set down {e0} to {e1} mm from their targets, and the dolly lines up under the cart within 4 mm").format(e0=f0(err_min), e1=f0(err_max)),
              _("Placement error of the cart centre at each drop-off point (left) and dolly-to-cart offset when the lift starts (right)"),
              source=_("Design: 18/11 report p.7 (stops within millimetres at hand-over points). Emulated set_pos / align_pos stop tolerance: 10 mm, 0.5 degrees"))
    cats = [f"{p['no']}  {p['label']}" for p in P]
    bar_chart(s, 0.71, 2.2, 6.4, 4.2, cats, [p["drop"]["error_mm"] for p in P], SERIES, _("placement error [mm]"), 30, 10, fmt='0" mm"')
    text(s, 0.71, 6.45, 6.4, 0.5, _("Transport colours as on the map. The 10 mm stop tolerance of the emulator sets the floor; the real robot's figure comes from the single-unit test."),
         size=10.5 if LANG == "en" else 10, color="sub", spacing=1.05)
    rows = []
    for p in P:
        off = p["pick"].get("dolly_cart_offset") or {}
        if p["cycle_detail"]["docked_at_start"]:
            rows.append([f"{p['no']}  {p['label']}", (_("already under the cart"), {"color": "sub"}), "", ""])
        else:
            rows.append([f"{p['no']}  {p['label']}", f"{abs(off['lon_mm']):.0f} mm", f"{abs(off['lat_mm']):.0f} mm", f"{abs(off['yaw_deg']):.1f}\u00b0"])
    text(s, 7.5, 2.2, 5.2, 0.35, _("Alignment under the cart at lift"), size=14, bold=True, color="navy")
    table(s, 7.5, 2.65, [1.5, 1.25, 1.25, 1.2], rows, row_h=0.42, size=11.5 if LANG == "en" else 11,
          header=[_("transport"), _("along cart"), _("across cart"), _("yaw")])
    text(s, 7.5, 5.3, 5.2, 1.5, [_("Both numbers are inside the 10 mm / 0.5 degree tolerance of the emulated align_pos, so the lift always starts with the deck centred under the cart floor."),
                                 _("The lift raises the cart by 60 mm (casters 35 mm off the floor) in about 3 s; lowering takes the same time.")],
         size=11.5 if LANG == "en" else 11, color="ink", spacing=1.1, after=6)

    # 11 speed, width, clearance ------------------------------------------------------------
    s = frame(prs, _("Speed and clearance"), _("Speed stays under the 0.65 m/s limit and the train keeps 26 cm or more from everything except at one junction"),
              _("TriOrb speed (1 s maxima) and smallest distance from the train to walls, equipment and other carts (1 s minima)"),
              source=_("Design: 18/11 report p.7 (0.65 m/s), 12/9 report p.10 (1.20 m with cart), p.11 (0.10 m margin). Clearance computed from the logged poses and the scene geometry"))
    xmax = float(S["t"][-1])
    sp_series, cl_series = [], []
    for ph in S["phases"]:
        pts_v = [(t, v) for t, v in zip(S["t"], S["speed"]) if v is not None and ph["t_start"] <= t <= ph["t_end"]]
        pts_c = [(t, min(c, 3.0)) for t, c in zip(S["t"], S["clearance"]) if c is not None and ph["t_start"] <= t <= ph["t_end"]]
        name = f"{ph['no']} {ph['label']}"
        sp_series.append((name, pts_v, {"color": SERIES[ph["no"] - 1]}))
        cl_series.append((name, pts_c, {"color": SERIES[ph["no"] - 1]}))
    sp_series.append((_("limit 0.65 m/s"), [(0, 0.65), (xmax, 0.65)], {"color": "9B315F", "width": 1.25}))
    cl_series.append((_("margin 0.10 m"), [(0, 0.10), (xmax, 0.10)], {"color": "9B315F", "width": 1.25}))
    xy_chart(s, 0.6, 2.15, 6.1, 3.85, sp_series, _("time from mission start [s]"), _("speed [m/s]"), 0, 0.7, 0.1, xmax)
    xy_chart(s, 6.75, 2.15, 6.1, 3.85, cl_series, _("time from mission start [s]"), _("smallest gap [m], capped at 3 m"), 0, 3.0, 0.5, xmax)
    chips = [("ok", _("Swept width {w} m with a cart (design 1.20 m)").format(w=f2(swept_w))),
             ("ok", _("Storage slot: {g} cm between carts, {h} cm per side").format(g=f0(100 * storage_gap), h=f0(100 * storage_gap / 2)) if storage_gap else _("Storage slot gap n/a")),
             ("bad", _("Conveyor junction: {g} cm to the roller infeed while turning empty").format(g=f0(100 * gap_min)))]
    for i, (v, lab) in enumerate(chips):
        chip(s, 0.6 + i * 4.1, 6.2, 3.95, 0.6, v, lab, size=11 if LANG == "en" else 10.5)

    # 12 turning circle ----------------------------------------------------------------------
    s = frame(prs, _("Turning in place"), _("Turning about the TriOrb sweeps a {d} m circle with a cart, 2.3 times the 1.48 m of the under-cart design").format(d=f1(spin_d_max)),
              _("Design circles from the 9 Dec report next to the swept circle measured on the first loaded turn of R1"),
              source=_("Design: 12/9 report p.11 (1.48 m under-cart, 2.75 m front-fork, 0.10 m margin, 3 x 3 m square). Measured: cart corner positions from the run log"))
    picture(s, img("07_turning.png"), 1.15, 2.1, w=11.0)
    text(s, 1.15, 6.3, 11.0, 0.7, [
        [(_("Why: "), {"bold": True, "color": "navy"}),
         (_("the cart centre sits 1.10 m behind the pivot, so its far corner sweeps a {r} m radius. All {n} turns of the run happen at aisle intersections, where this fits; in a plain 3 m aisle it does not. ")
          .format(r=f2(spin_d_max / 2), n=n_spins), {}),
         (_("Pivoting about the middle of the train instead would give about {m} m (geometry, not yet simulated).").format(m=f1(mid_d)), {"color": "sub"})]],
        size=11.5 if LANG == "en" else 11, color="ink", spacing=1.1)

    # 13 line-up room ------------------------------------------------------------------------
    s = frame(prs, _("Lining up for pick-up"), _("Lining up and sliding under the cart takes {l0} to {l1} m of straight run, twice the 1.49 m of the under-cart design").format(l0=f1(min(lineups)), l1=f1(max(lineups))),
              _("Design values from the 9 Dec report next to the measured approach of R1 (align_pos starts 2.30 m before the dock point)"),
              source=_("Design: 12/9 report p.12 (1.49 m under-cart, 2.22 m front-fork). Measured: robot pose at the align_pos call and the cart pose, all three pick-ups"))
    picture(s, img("08_lineup.png"), 1.15, 2.1, w=11.0)
    text(s, 1.15, 6.25, 11.0, 0.7, [
        [(_("Why: "), {"bold": True, "color": "navy"}),
         (_("the docked train is {L} m long from the robot's rear to the far edge of the cart, so even a zero-length approach cannot reach 1.49 m. "
            "The 2.30 m pre-dock run is a parameter and can be shortened towards that length; the spots in this layout have the room.").format(L=f2(length_docked)), {})]],
        size=11.5 if LANG == "en" else 11, color="ink", spacing=1.1)

    # 14 summary table ---------------------------------------------------------------------
    s = frame(prs, _("Specification check"), _("{ok} of {n} specification items are met in simulation; the three misses all come from the length of the towed train").format(ok=counts['ok'], n=len(SUMMARY)),
              source=_("Sources: Airport Cargo progress report 18 Nov 2026 (PDF) and progress report 9 Dec 2026 (PPT), Group D"))
    rows = []
    for v, item, src, meas in SUMMARY:
        ch, col, _bg = MARK[v]
        rows.append([(ch, {"color": col, "bold": True, "size": 14}), [(item, {"bold": True}), ("  " + src, {"color": "sub", "size": 9.5})], meas])
    table(s, 0.71, 1.7, [0.45, 4.0, 7.45], rows, row_h=0.41, size=10.5 if LANG == "en" else 10, header=["", _("design item and source"), _("measured in simulation")])

    # 15 next steps -----------------------------------------------------------------------
    s = frame(prs, _("Next steps"), _("Four follow-ups would close the gaps the run exposed"), _("In order of effect on the design decision"))
    cards = [(_("Turning policy"), _("Decide whether turning only at the four intersections is acceptable, or add a pivot about the train's middle (about {m} m) and simulate it.").format(m=f1(mid_d))),
             (_("Shorter approach"), _("Shorten the 2.30 m pre-dock run towards the {L} m train length and re-check the align errors.").format(L=f2(length_docked))),
             (_("Conveyor junction"), _("Move the turn point or turn before the roller infeed so the empty train keeps the 0.10 m margin (now {g} cm).").format(g=f0(100 * gap_min))),
             (_("Real-robot numbers"), _("Repeat the cycle on the single-unit test with the real TriOrb API and compare align_pos accuracy, lift time and speed with these figures."))]
    for i, (h, b) in enumerate(cards):
        x = 0.71 + i * 3.0
        panel(s, x, 2.3, 2.8, 3.2, fill="white", line="border")
        panel(s, x + 0.25, 2.55, 0.55, 0.55, fill="navy", line=None, rounded=True)
        text(s, x + 0.25, 2.55, 0.55, 0.55, str(i + 1), size=16, color="white", font=HEAD, align=PP_ALIGN.CENTER, anchor=MSO_ANCHOR.MIDDLE)
        text(s, x + 0.25, 3.25, 2.3, 0.4, h, size=15, bold=True, color="navy")
        text(s, x + 0.25, 3.7, 2.3, 1.7, b, size=12 if LANG == "en" else 11, color="ink", spacing=1.1)
    text(s, 0.71, 5.8, 11.9, 0.9, _("Not in scope of this check: ULD handling, picking and moving parcels between cart and conveyor, and the cart-clearance / 32 mm drive-height item of the 9 Dec report, "
                                    "which needs the real cart and dolly."), size=11.5 if LANG == "en" else 11, color="sub", spacing=1.1)

    prs.save(out_path)
    print("saved", out_path, "slides:", len(prs.slides))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--lang", default="en", choices=["en", "ja"])
    ap.add_argument("--fig", default=None)
    ap.add_argument("--out", default=None)
    ap.add_argument("--videos", default=os.path.join(ROOT, "docs", "videos"), help="folder written by compose_videos.py ('' = no video slides)")
    ap.add_argument("--log", default=os.path.join(ROOT, "logs", "flow_20261221_151055"))
    ap.add_argument("--replay", default=os.path.join(ROOT, "logs", "replay_video"))
    a = ap.parse_args()
    set_lang(a.lang)
    suffix = "_ja" if a.lang == "ja" else ""
    build(a.fig or os.path.join(ROOT, "docs", "images", "flow_check" + suffix),
          a.out or os.path.join(ROOT, "docs", "TriOrb_A-method_simulation_vs_design" + suffix + ".pptx"), a.videos, a.log, a.replay)
