#!/usr/bin/env python3
"""Deck on the simulation with the official A-method model and the unpowered, towed dolly.

    python3 scripts/build_tow_deck.py [--lang en|ja] [--out docs/<name>.pptx]

Needs python-pptx (WSL).  Figures and metrics.json come from scripts/tow_figs.py, stills from
scripts/render_model.py, videos from isaac/replay_tow.py and scripts/compose_videos.py --out docs/videos_official.
"""
import argparse, csv, json, os
import build_flow_deck as F
from build_flow_deck import Inches, MSO_ANCHOR, MSO_SHAPE, PP_ALIGN, Presentation, Pt, frame, panel, rgb, table, text, tile
from pptx.enum.shapes import MSO_CONNECTOR
from pptx.oxml.ns import qn

IMG = os.path.join(F.ROOT, "docs", "images")
MID, CEN = MSO_ANCHOR.MIDDLE, PP_ALIGN.CENTER
LOG = os.path.join(F.ROOT, "logs", "flow_20261229_182629"); REPLAY = os.path.join(F.ROOT, "logs", "replay_tow")
JA = False


def t(en, ja):
    return ja if JA else en


def pic(s, path, x, y, w, h, alt, crop=True):
    """Fill the box w x h with the picture (cropped) or fit it inside, with alt text."""
    from PIL import Image
    iw, ih = Image.open(path).size
    if crop:
        p = s.shapes.add_picture(path, Inches(x), Inches(y), Inches(w), Inches(h)); r = (iw / ih) / (w / h)
        if r > 1: p.crop_left = p.crop_right = (1 - 1 / r) / 2
        else: p.crop_top = p.crop_bottom = (1 - r) / 2
    else:
        k = min(w / iw, h / ih); p = s.shapes.add_picture(path, Inches(x + (w - iw * k) / 2), Inches(y + (h - ih * k) / 2), Inches(iw * k), Inches(ih * k))
    p._element.nvPicPr.cNvPr.set("descr", alt)
    return p


def box(s, x, y, w, h, head, sub="", fill="panel", line="border", color="navy", size=13, dash=False):
    p = panel(s, x, y, w, h, fill=fill, line=line, rounded=True, width=1.25 if dash else 0.75)
    if dash:
        from pptx.enum.dml import MSO_LINE
        p.line.dash_style = MSO_LINE.DASH
    lines = [[(head, {"bold": True, "color": color, "size": size})]]
    for q in (sub.split("\n") if sub else []):
        lines.append([(q, {"size": size - 1.5, "color": "sub"})])
    text(s, x + 0.1, y, w - 0.2, h, lines, anchor=MID, align=CEN)


def arrow(s, x0, y0, x1, y1, color="475D68", dash=False):
    c = s.shapes.add_connector(MSO_CONNECTOR.STRAIGHT, Inches(x0), Inches(y0), Inches(x1), Inches(y1))
    c.line.color.rgb = rgb(color); c.line.width = Pt(1.75)
    ln = c.line._get_or_add_ln()
    if dash: ln.append(ln.makeelement(qn("a:prstDash"), {"val": "dash"}))
    ln.append(ln.makeelement(qn("a:tailEnd"), {"type": "triangle"}))


def points(s, x, y, w, h, items, size=14):
    lines = []
    for head, body in items:
        lines.append([(head, {"bold": True, "color": "navy", "size": size + 1})])
        lines.append([(body, {"size": size})])
    tb = text(s, x, y, w, h, lines, size=size, spacing=1.08)
    for i, p in enumerate(tb.text_frame.paragraphs):
        p.space_after = Pt(12 if i % 2 else 2)


def mono(q, col="ink"):
    return (q, {"font": "Consolas", "color": col, "size": 11})


def video_moments(no):
    """[(seconds into the video, text)] for the key events of one transport, and the length of the video."""
    meta = json.load(open(os.path.join(REPLAY, f"R{no}.json"))); ts = [f["t"] for f in meta["frames"]]
    at = lambda q: next((i for i, v in enumerate(ts) if v >= q), len(ts) - 1) / meta["fps"]  # noqa: E731
    label = {"step:dock": t("backs in under the cage", "後退してカゴ車の下へ入る"), "up": t("lifts the cage", "カゴ車を持ち上げる"), "step:tow": t("pulls the cage to the target area", "カゴ車を引いて目的地へ走る"),
             "step:place": t("backs into the cage position", "後退して置き場へ入れる"), "down": t("lowers the cage", "カゴ車を下ろす")}
    out, lifted = [], False
    with open(os.path.join(LOG, "events.csv"), newline="", encoding="utf-8") as f:
        for e in csv.DictReader(f):
            if not e["t_sim"] or int(e["phase_no"]) != no: continue
            key = e["detail"] if e["event"] == "api:run_lifter" else e["event"]
            if key == "step:tow" and not lifted:
                if not out: out.append((0.0, t("drives to the cage", "カゴ車へ向かう")))
                continue
            if key == "step:tow" and out[-1][1] == label["down"]:
                out.append((at(float(e["t_sim"])), t("leaves the cage and returns", "カゴ車から離れて戻る"))); continue
            lifted = lifted or key == "up"
            if key in label: out.append((at(float(e["t_sim"])), label[key]))
    return out, len(ts) / meta["fps"]


def video_slide(prs, k, name):
    mom, dur = video_moments(k)
    s = frame(prs, t(f"Video {k} of 5", f"動画 {k} / 5"), name, t("3D replay of the recorded run", "記録した走行の3D再生"))
    stem = os.path.join(F.ROOT, "docs", "videos_official", f"{k:02d}_{['R1', 'R4', 'R2', 'R3', 'R4'][k - 1]}")
    m = s.shapes.add_movie(stem + ".mp4", Inches(0.71), Inches(2.15), Inches(8.4), Inches(4.725), poster_frame_image=stem + ".png", mime_type="video/mp4")
    m._element.nvPicPr.cNvPr.set("descr", t(f"Video: {name}", f"動画：{name}"))
    table(s, 9.4, 2.15, [0.7, 2.55], [[f"{int(q) // 60}:{int(q) % 60:02d}", lab] for q, lab in mom], row_h=0.5, size=13, header=[t("Time", "時間"), t("What happens", "内容")])
    text(s, 9.4, 6.0, 3.25, 0.9, t(f"Click the picture to play ({dur:.0f} s). Driving is shown at 8x speed, reversing and lifting at 3x.", f"画像をクリックすると再生（{dur:.0f}秒）。走行は8倍速、後退と昇降は3倍速。"), size=13, color="sub")


def build(M, out):
    lang = "ja" if JA else "en"; fig = os.path.join(IMG, "tow_check", lang); P = M["phases"]
    prs = Presentation(); prs.slide_width, prs.slide_height = Inches(13.333), Inches(7.5)
    NOW, PLAN = t("Implemented now", "現在（実装済み）"), t("Planned, not implemented", "実装予定（未実装）")
    route = [t("Unloading area to belt-conveyor infeed", "荷下ろし場からコンベア投入口へ"), t("Empty cage back to unloading area", "空のカゴ車を荷下ろし場へ返却"),
             t("X-ray exit to storage", "X線出口から保管場へ"), t("Storage to ULD build-up station", "保管場からULD組み付け場へ"), t("Empty cage back to unloading area", "空のカゴ車を荷下ろし場へ返却")]

    # 1
    s = prs.slides.add_slide(prs.slide_layouts[6])
    text(s, 0.71, 1.5, 5.6, 2.3, t("A-method simulation with the official dolly model", "正式な台車モデルによる\nA方式シミュレーション"), size=34 if not JA else 30, color="title", font=F.HEAD, anchor=MSO_ANCHOR.BOTTOM)
    text(s, 0.71, 4.0, 5.4, 1.6, t("TriOrb BASE pulls an unpowered lift dolly through the whole cargo flow. Includes the ROS 2 topic lists, now and planned, and how the live position is obtained.",
                                 "モーターのない昇降台車をTriOrb BASEが牽引し、全搬送を走行。ROS 2トピック一覧（現在と実装予定）、リアルタイム位置の取得方法も示します。"), size=16, color="sub", spacing=1.15)
    pic(s, os.path.join(IMG, "official", "tow_cage.png"), 6.6, 0, 6.733, 7.5, t("TriOrb towing the lift dolly with a loaded cage cart", "荷物を積んだカゴ車を載せた台車を牽引するTriOrb"))

    # 2 model
    s = frame(prs, t("Model", "モデル"), t("Official dolly model, realistic TriOrb and cage shapes", "台車は正式モデル、TriOrbとカゴ車は実物の形に合わせた"))
    pic(s, os.path.join(IMG, "official", "dolly_low.png"), 0.71, 2.0, 6.9, 4.6, t("Lift dolly coupled to the TriOrb, rails lowered", "TriOrbに連結した昇降台車（下降状態）"))
    rows = [[t("TriOrb body", "TriOrb本体"), t("494 mm wide, 148 mm high. Not CAD: made from published sizes and pictures", "幅494 mm、高さ148 mm。CADではなく、公表寸法と製品画像から作成")], [t("Dolly frame", "台車フレーム"), "850 × 548 mm"],
            [t("Hitch", "連結部"), t("One vertical pin, turns up to ±25°", "縦ピン1本、±25°まで回転")], [t("Dolly wheels", "台車の車輪"), t("Four casters, no drive motor", "キャスター4輪、走行モーターなし")],
            [t("Lift", "昇降"), t("43 mm stroke, one lift motor", "43 mm、昇降用モーター1台")], [t("Cage cart", "カゴ車"), t("1,000 × 800 × 1,700 mm, shaped after site photos. Underside assumed", "1,000 × 800 × 1,700 mm。現場写真の形で、下面は仮定")], [t("Lifted mass", "持ち上げる質量"), t("90 kg in the simulation (assumed)", "シミュレーションでは90 kg（仮定）")]]
    table(s, 7.95, 2.0, [1.55, 3.15], [[(a, {"bold": True, "color": "navy"}), b] for a, b in rows], row_h=0.62, size=12.5)

    # 3 towing
    s = frame(prs, t("Route planning", "走行経路計画"), t("The dolly only follows, so routes are planned for the dolly first", "台車は引かれて付いてくるだけなので、台車が通れる経路を先に決める"))
    pic(s, os.path.join(fig, "corner.png"), 0.71, 1.95, 4.4, 4.8, t("Dolly and TriOrb drawn along one corner", "曲がり角での台車とTriOrbの位置"), crop=False)
    points(s, 5.5, 1.95, 7.1, 2.5, [
        (t("Gradual corners", "角は少しずつ曲がる"), t("The dolly cannot move sideways or turn in place. Curves are smooth enough to keep the hitch angle inside ±25°.", "台車は真横移動やその場旋回ができない。連結部の角度が±25°に収まる曲線でつなぐ。")),
        (t("TriOrb takes the outer line", "TriOrbは外側を通る"), t("Its path (dashed) is computed back from the dolly path (blue), because the dolly cuts the corner.", "台車は内側に入り込むため、台車の経路（青）から逆算してTriOrbの経路（破線）を決める。"))], 14)
    pic(s, os.path.join(fig, "hitch.png"), 5.4, 4.2, 7.2, 2.6, t("Hitch angle over the whole run", "全走行中の連結部の角度"), crop=False)

    # 4 reversing
    s = frame(prs, t("Dolly wheels", "台車の車輪"), t("Backing under a cage needs the two rear casters held straight", "カゴ車の下への後退は、後ろ2輪の向きを固定したときだけ安定した"))
    tile(s, 0.71, 2.0, 3.4, 2.05, t("2 of 16", "16回中2回"), t("Backed in within tolerance with four free casters, as in the CAD model", "4輪とも自在（正式モデルのまま）で許容内に入れた回数"), color="rose")
    tile(s, 0.71, 4.3, 3.4, 2.05, t("24 of 24", "24回中24回"), t("Backed in within tolerance with the rear two held straight", "後ろ2輪を直進方向に固定して許容内に入れた回数"))
    points(s, 4.6, 2.0, 8.0, 4.6, [
        (t("Why it is needed", "必要になる理由"), t("The dolly enters under the cage in reverse. When a free caster is pushed backwards it swings round, and the dolly drifts sideways, by more than 0.6 m in the worst case.", "台車は後ろ向きにカゴ車の下へ入る。自在キャスターは後ろへ押されると向きが反転し、台車が横へ流れる（最大で0.6 m以上）。")),
        (t("Setting used: rear two fixed, front two free", "採用した設定：後ろ2輪固定、前2輪自在"), t("Every run shown here uses this setting. It differs from the official CAD model, where all four casters are free.", "この資料の走行はすべてこの設定で行った。4輪とも自在輪の正式モデルとは、ここが異なる。")),
        (t("To confirm with the designer", "設計者に確認すること"), t("Whether the rear two wheels can be fixed casters or casters with a swivel lock.", "後ろ2輪を固定輪か、旋回ロック付きキャスターにできるか。"))], 15)

    # 5 whole flow
    s = frame(prs, t("Result", "結果"), t("All five transports finished in one run through ROS 2", "ROS 2経由の通し走行で、5つの搬送をすべて完了した"))
    pic(s, os.path.join(fig, "route.png"), 0.6, 1.8, 5.6, 5.1, t("Route of the dolly in the warehouse", "倉庫内での台車の経路"), crop=False)
    rows = [[str(i + 1), route[i], f"{p['dist']:.0f} m", f"{p['seconds'] / 60:.1f}", f"{p['hitch']:.0f}°", f"{p['err_mm']:.0f} mm"] for i, p in enumerate(P)]
    table(s, 6.4, 1.9, [0.35, 2.7, 0.9, 0.85, 0.75, 0.85], rows, row_h=0.52, size=12, header=["", t("Transport", "搬送"), t("Distance", "距離"), t("Minutes", "分"), t("Hitch", "連結角"), t("Error", "位置ずれ")])
    gap = min(p["gap_mm"] for p in P)
    text(s, 6.4, 5.25, 6.3, 1.5, [t(f"Total {M['dist']:.0f} m in {M['total_s'] / 60:.1f} minutes, of which {M['push']:.0f} m in reverse.", f"合計{M['dist']:.0f} m、{M['total_s'] / 60:.1f}分。うち後退は{M['push']:.0f} m。"),
                                  t(f"Smallest gap to walls, equipment and other cages: {gap / 10:.0f} cm.", f"壁・設備・ほかのカゴ車との最小のすき間は{gap / 10:.0f} cm。"),
                                  t(f"The dolly left its planned line by up to {max(p['path_err_mm'] for p in P) / 10:.0f} cm.", f"台車の、計画した経路からのずれは最大{max(p['path_err_mm'] for p in P) / 10:.0f} cm。"),
                                  t(f"The other {M['n_other']} cages moved {M['other_mm']:.0f} mm.", f"ほかの{M['n_other']}台のカゴ車の移動は{M['other_mm']:.0f} mm。")], size=14, after=6)

    # 6 trajectories
    s = frame(prs, t("Trajectories", "軌跡"), t("Forward between areas, short reverse at each cage position", "区間の移動は前進で引き、カゴ車の位置でだけ短く後退する"))
    text(s, 0.71, 1.68, 11.9, 0.35, [[(t("Blue: pulling   ", "青：引く　"), {"color": "257DE0", "bold": True}), (t("Orange: pushing back   ", "オレンジ：押して後退　"), {"color": "D9480F", "bold": True}), (t("A: cage picked up   B: cage put down", "A：持ち上げた位置　B：下ろした位置"), {"color": "sub"})]], size=13)
    for k, x, y, w, h in ((1, 0.71, 2.15, 3.2, 4.45), (2, 4.0, 2.15, 3.2, 4.45), (3, 7.4, 2.15, 5.2, 1.45), (4, 7.4, 4.0, 2.5, 2.9), (5, 10.1, 4.0, 2.5, 2.9)):
        text(s, x, y, w, 0.3, f"{k}  " + [t("To infeed", "投入口へ"), t("Empty return", "空の返却"), t("X-ray exit to storage", "X線出口から保管場へ"), t("To ULD station", "ULD場へ"), t("Empty return", "空の返却")][k - 1], size=12, bold=True, color="navy")
        pic(s, os.path.join(fig, f"transport_{k}.png"), x, y + 0.3, w, h - 0.3, t(f"Trajectory of transport {k}", f"搬送{k}の軌跡"), crop=False)

    # videos, one per transport
    for k in range(1, 6):
        video_slide(prs, k, route[k - 1])

    # current topics
    TR = "/triorb01"
    hdr = [t("Topic", "トピック"), t("Message type", "メッセージ型"), t("Role", "役割")]
    s = frame(prs, NOW, t("Current topics: what the robot side subscribes to", "現在のトピック：ロボット側がサブスクライブするもの"), t("Subscriber: TriOrb API emulator, which stands in for the real TriOrb software", "サブスクライバー：実機のTriOrbソフトの代わりをする「TriOrb APIエミュレータ」"))
    I = "triorb_drive_interface/"
    rows = [("/drive/run_vel", I + "TriorbRunVel3", t("Drive by velocity. Used for all towing", "速度指令。牽引走行はすべてこれを使用"), 1), ("/drive/run_lifter", "std_msgs/String", t("Lift up or down", "リフトの上げ下げ"), 1), ("/drive/wakeup", "std_msgs/Empty", t("Motor on", "モーター起動"), 1),
            ("/drive/sleep, stop, pause, restart", "std_msgs/Empty", t("Motor off, stop, pause, resume", "モーター停止、停止、一時停止、再開"), 0), ("/drive/run_pos", I + "TriorbRunPos3", t("Move by a relative distance", "相対移動"), 0),
            ("/drive/set_pos", I + "TriorbSetPos3", t("Move to a position", "指定位置へ移動"), 0), ("/drive/align_pos", I + "TriorbAlignPos3", t("Fine alignment to a target", "目標への精密位置合わせ"), 0), ("/cmd_vel", "geometry_msgs/Twist", t("Manual driving", "手動操作"), 0),
            ("/srv/drive/set_pos", t("service", "サービス"), t("Move to a position", "指定位置へ移動"), -1), ("/action/drive/set_path", t("action", "アクション"), t("Follow waypoints", "経由点を追従"), -1)]
    table(s, 0.71, 2.2, [3.6, 3.5, 3.3, 1.5], [[mono(a), (b, {"color": "sub"}) if u < 0 else mono(b, "sub"), c, (t("Mission", "搬送ミッション") if u > 0 else t("none yet", "なし"), {"color": "teal" if u > 0 else "sub", "bold": u > 0})] for a, b, c, u in rows], row_h=0.4, size=12, header=hdr + [t("Publisher", "パブリッシャー")])
    text(s, 0.71, 6.68, 11.9, 0.3, t("All names start with /triorb01. The positioning commands are not used while towing because they do not consider the dolly.", "名前はすべて先頭に /triorb01 が付く。位置指定の命令は台車を考慮しないため、牽引中は使わない。"), size=12, color="sub")

    s = frame(prs, NOW, t("Current topics: what the robot side publishes, and simulator links", "現在のトピック：ロボット側がパブリッシュするものと、シミュレータ接続"))
    rows = [("/triorb01/vslam/robot_pose", "TriorbPos3", t("API emulator", "APIエミュレータ"), t("Mission", "搬送ミッション"), t("Position x, y, deg (10 per second)", "位置 x, y, deg（毎秒10回）")),
            ("/triorb01/robot/status", "RobotStatus", t("API emulator", "APIエミュレータ"), t("none yet", "なし"), t("Robot state, battery (2 per second)", "状態、バッテリー（毎秒2回）")),
            ("/triorb01/drive/state", "TriorbRunState", t("API emulator", "APIエミュレータ"), t("none yet", "なし"), t("Driving state (1 per second)", "走行状態（毎秒1回）")),
            ("/triorb01/drive/result, run_pos/result", "TriorbRunResult, String", t("API emulator", "APIエミュレータ"), t("none yet", "なし"), t("Result of a move", "移動の結果")),
            ("/triorb01/lifter/result", "String", t("API emulator", "APIエミュレータ"), t("Mission", "搬送ミッション"), t("Lift finished", "リフト完了")),
            ("/triorb01/mission/status", "String", t("Mission", "搬送ミッション"), t("none yet", "なし"), t("Current transport step", "現在の搬送手順")),
            ("/sim/triorb01/odom, scan, state", "Odometry, LaserScan, String", t("Simulator link", "シミュレータ接続"), t("Emulator, mission", "エミュレータ、ミッション"), t("True position, laser, hitch angle", "真の位置、レーザー、連結角")),
            ("/sim/carts", "String", t("Simulator link", "シミュレータ接続"), t("Emulator, mission", "エミュレータ、ミッション"), t("Position of every cage", "全カゴ車の位置")),
            ("/sim/triorb01/cmd_vel, lifter_cmd", "Twist, String", t("API emulator", "APIエミュレータ"), t("Simulator link", "シミュレータ接続"), t("Drive and lift commands", "走行とリフトの指令")),
            ("/sim/cart_cargo, capture", "String", t("Mission", "搬送ミッション"), t("Simulator link", "シミュレータ接続"), t("Show or hide parcels, screenshot", "荷物の表示切替、画面保存")),
            ("/clock, /tf, /sim/markers", "Clock, TFMessage, MarkerArray", t("Simulator link", "シミュレータ接続"), "RViz", t("Time and display", "時刻と表示"))]
    table(s, 0.71, 1.85, [3.7, 2.45, 1.6, 1.75, 2.45], [[mono(a), mono(b, "sub"), c, d, e] for a, b, c, d, e in rows], row_h=0.41, size=11, header=[t("Topic", "トピック"), t("Type", "型"), t("Publisher", "パブリッシャー"), t("Subscriber", "サブスクライバー"), t("Content", "内容")])

    # 9 planned overview
    s = frame(prs, PLAN, t("Planned: a gateway connects the WMS to ROS 2", "実装予定：ゲートウェイでWMSとROS 2をつなぐ"), t("Dashed parts do not exist yet. Names are proposals.", "破線の部分はまだ存在しない。名前は案。"))
    y = 2.65
    box(s, 0.71, y, 2.7, 2.2, t("WMS", "WMS"), t("orders, stock,\nmap view", "注文、在庫、\nマップ表示"), fill="white")
    box(s, 5.3, y, 2.7, 2.2, t("WMS gateway", "WMSゲートウェイ"), t("new ROS 2 node", "新しいROS 2ノード"), fill="FEF3D6", line="8A5A00", dash=True)
    box(s, 9.9, y, 2.7, 2.2, t("Mission and TriOrb", "搬送ミッションとTriOrb"), t("runs the transport", "搬送を実行"), fill="white")
    for a0, a1, yy, l1 in ((3.45, 5.25, 3.1, t("transport order", "搬送の注文")), (8.05, 9.85, 3.1, t("order", "注文")), (5.25, 3.45, 4.25, t("status, position", "状態、位置")), (9.85, 8.05, 4.25, t("status, position", "状態、位置"))):
        arrow(s, a0, yy, a1, yy, color="8A5A00", dash=True); text(s, min(a0, a1), yy - 0.36, 1.8, 0.3, l1, size=12, color="sub", align=CEN)
    text(s, 3.45, 5.0, 1.8, 0.35, "HTTP / WebSocket", size=11.5, color="sub", align=CEN); text(s, 8.05, 5.0, 1.8, 0.35, "ROS 2", size=11.5, color="sub", align=CEN)
    points(s, 0.71, 5.55, 11.9, 1.3, [(t("What has to change on the WMS side", "WMS側で必要な変更"), t("The current WMS page simulates its robots inside the browser and has no network interface. It needs to send orders and read events through the gateway.", "今のWMS画面はブラウザの中だけでロボットを模擬しており、通信機能がない。ゲートウェイへ注文を送り、イベントを受け取る処理が必要。"))], 14)

    # 10 planned lists
    s = frame(prs, PLAN, t("Planned publishers, subscribers and topics", "実装予定のパブリッシャー、サブスクライバー、トピック一覧"))
    gw, ms = t("Gateway", "ゲートウェイ"), t("Mission", "搬送ミッション")
    new, old = (t("New", "新規"), {"color": "warn", "bold": True}), (t("Exists", "既存"), {"color": "teal", "bold": True})
    rows = [[mono("/triorb01/mission/order"), new, gw, ms, t("Order number, cage, from, to", "注文番号、カゴ車、出発地、目的地")], [mono("/triorb01/mission/order_status"), new, ms, gw, t("Progress of each order", "注文ごとの進み具合")],
            [mono("/triorb01/dolly/hitch_angle"), new, t("Hitch sensor", "連結角センサ"), ms, t("Hitch angle, replaces the simulator value", "連結部の角度。シミュレータの値の代わり")],
            [mono("/triorb01/vslam/robot_pose"), old, "TriOrb", t("Mission, gateway (new)", "ミッション、ゲートウェイ（追加）"), t("Live position", "リアルタイム位置")], [mono("/triorb01/robot/status"), old, "TriOrb", t("Gateway (new)", "ゲートウェイ（追加）"), t("Robot state, battery", "状態、バッテリー")]]
    text(s, 0.71, 1.75, 8, 0.32, t("ROS 2 side", "ROS 2側"), size=14, bold=True, color="navy")
    table(s, 0.71, 2.08, [3.35, 0.8, 1.8, 2.55, 3.4], rows, row_h=0.39, size=12, header=[t("Topic", "トピック"), "", t("Publisher", "パブリッシャー"), t("Subscriber", "サブスクライバー"), t("Content", "内容")])
    text(s, 0.71, 4.68, 8, 0.32, t("WMS side, all new", "WMS側（すべて新規）"), size=14, bold=True, color="navy")
    rows = [[mono("POST /api/v1/orders"), t("WMS to gateway", "WMSからゲートウェイへ"), t("Request a transport. Reply: accepted, or rejected with the reason", "搬送の依頼。受付、または理由つきの拒否を返す")],
            [mono("WebSocket /api/v1/events"), t("Gateway to WMS", "ゲートウェイからWMSへ"), t("Order status on change, robot position about twice a second", "注文状態は変化時、ロボット位置は毎秒約2回")],
            [mono("GET /api/v1/state"), t("WMS to gateway", "WMSからゲートウェイへ"), t("Read the full current state, for example after reconnecting", "現在の状態をまとめて取得（再接続後など）")]]
    table(s, 0.71, 5.0, [3.35, 2.6, 5.95], rows, row_h=0.42, size=12, header=[t("Interface", "インターフェース"), t("Direction", "向き"), t("Content", "内容")])

    # 11 position
    s = frame(prs, t("Live position", "リアルタイム位置"), t("On the real robot, cameras give the position. In the simulation it is the exact value", "実機はカメラで位置を求め、シミュレーションは正確な値をそのまま使う"))
    text(s, 0.71, 1.8, 6, 0.32, t("Real TriOrb", "実機のTriOrb"), size=15, bold=True, color="navy")
    box(s, 0.71, 2.2, 2.35, 0.95, t("Stereo cameras", "ステレオカメラ"), t("images of surroundings", "周囲の画像"), fill="white")
    box(s, 3.6, 2.2, 2.75, 0.95, "Visual SLAM", t("compares with stored map", "作成済みの地図と照合"))
    box(s, 6.9, 2.2, 2.75, 0.95, "/vslam/robot_pose", "x, y, deg", fill="E3F5E6")
    box(s, 0.71, 3.4, 2.35, 0.95, t("Wheel rotation, IMU", "車輪の回転、IMU"), t("movement since last time", "直前からの動き"), fill="white")
    box(s, 3.6, 3.4, 2.75, 0.95, t("Dead reckoning", "デッドレコニング"), t("combines all three", "3つを合わせて推定"))
    box(s, 6.9, 3.4, 2.75, 0.95, "/triorb/dead_reckoning", "x, y, deg", fill="E3F5E6")
    box(s, 10.25, 2.2, 2.38, 2.15, t("WMS gateway", "WMSゲートウェイ"), t("planned\nabout 2 per second", "実装予定\n毎秒約2回配信"), fill="FEF3D6", line="8A5A00", dash=True)
    for a in ((3.06, 2.67, 3.6, 2.67), (6.35, 2.67, 6.9, 2.67), (3.06, 3.87, 3.6, 3.87), (6.35, 3.87, 6.9, 3.87), (4.97, 3.15, 4.97, 3.4)): arrow(s, *a)
    arrow(s, 9.65, 2.67, 10.25, 2.67, color="8A5A00", dash=True)
    text(s, 0.71, 4.7, 6, 0.32, t("Simulation today", "現在のシミュレーション"), size=15, bold=True, color="navy")
    box(s, 0.71, 5.1, 2.35, 0.95, "Isaac Sim", t("exact position", "正確な位置"), fill="white")
    box(s, 3.6, 5.1, 2.75, 0.95, t("API emulator", "APIエミュレータ"), t("passes it on, no error added", "誤差を加えず中継"))
    box(s, 6.9, 5.1, 2.75, 0.95, "/vslam/robot_pose", t("10 per second", "毎秒10回"), fill="E3F5E6")
    arrow(s, 3.06, 5.57, 3.6, 5.57); arrow(s, 6.35, 5.57, 6.9, 5.57)
    text(s, 0.71, 6.3, 11.9, 0.65, t("The topic name and format are the same, so the WMS side can stay unchanged when moving to the real robot. Camera position error is not yet simulated.", "トピックの名前と形式は同じなので、実機に替えてもWMS側はそのまま使える。カメラによる位置の誤差は、まだシミュレーションに入っていない。"), size=14)

    # 12 what is measured
    s = frame(prs, t("Live position", "リアルタイム位置"), t("The TriOrb knows only its own position. The dolly and cages need extra information", "TriOrbが分かるのは自分の位置だけ。台車とカゴ車には追加の情報が必要"))
    pic(s, os.path.join(IMG, "official", "tow_cage_top.png"), 0.71, 1.95, 4.3, 4.75, t("Top view of the train at the largest hitch angle", "連結角が最大のときの上面"))
    b = lambda q: (q, {"bold": True, "color": "navy"})
    rows = [[b("TriOrb"), t("Cameras and Visual SLAM, supported by wheel rotation and IMU", "カメラとVisual SLAM。車輪の回転とIMUで補う"), t("Exact value", "正確な値")],
            [b(t("Dolly", "台車")), t("Calculated from the TriOrb position and the hitch angle. An angle sensor at the pin has to be added", "TriOrbの位置と連結部の角度から計算。ピン部に角度センサの追加が必要"), t("Exact hitch angle", "正確な連結角")],
            [b(t("Cage on the dolly", "載せているカゴ車")), t("Same as the dolly", "台車と同じ"), t("Exact value", "正確な値")],
            [b(t("Parked cages", "置いてあるカゴ車")), t("Last put-down place recorded in the WMS, or markers read by a camera. Not decided", "最後に下ろした場所をWMSに記録、またはカメラでマーカーを読む。未決定"), t("Exact value", "正確な値")]]
    table(s, 5.35, 1.95, [1.55, 4.05, 1.65], rows, row_h=0.8, size=13, header=[t("What", "対象"), t("Real robot", "実機"), t("Simulation", "シミュレーション")])
    text(s, 5.35, 6.1, 7.25, 0.65, t("The laser scanner is used to slow down or stop near obstacles, not to find the position.", "レーザースキャナは障害物の近くで減速・停止するためのもので、位置の取得には使わない。"), size=13, color="sub")
    prs.core_properties.title = t("A-method simulation with the official dolly model", "正式な台車モデルによるA方式シミュレーション"); prs.core_properties.author = ""
    prs.save(out); print("wrote", out, len(prs.slides), "slides")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--lang", default="en"); ap.add_argument("--out"); ap.add_argument("--log", default=LOG, help="run folder logs/flow_...")
    a = ap.parse_args(); JA = a.lang == "ja"; LOG = a.log; F.set_lang(a.lang)
    build(json.load(open(os.path.join(IMG, "tow_check", "metrics.json"))), a.out or os.path.join(F.ROOT, "docs", f"TriOrb_A-method_official_model_{a.lang}.pptx"))
