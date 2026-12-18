"""The build report (SITE_DIR/report.html): what a build gave, for the person who approves it. One page, written
in Chinese, reading only what the build left in the site folder; its pictures are the folder's
own. Beside it report.en.html: the same findings in English, laid out as they are kept, without the sentences.
"""
from __future__ import annotations

import html
import json
from pathlib import Path

GRADES = {"full": "完整級", "navigation": "導航級", "overhead": "俯視級（手持掃描：離地很低和被桌面擋住的東西認不到）", None: "還沒到導航級"}
RESULTS = {"pass": "通過", "pending": "還沒做完", "fail": "沒過"}
KINDS = {"chair": "椅子", "desk": "辦公桌", "table": "桌子", "cabinet": "櫃子", "shelf": "架子", "unknown": "未知",
         "stool": "高腳椅", "wall": "牆", "column": "柱", "glass_wall": "玻璃牆", "fixture": "固定設施"}
SURE = {"high": "有把握", "medium": "大致確定", "low": "看不出來"}
LEFT = {"not judged": "還沒判斷", "no photo of it": "沒有照片拍到（那一區還沒拍）", "to be split": "幾件混在一起，要拆開", "no height measured": "沒量到高度",
        "its stools are not marked": "高腳椅還沒標位置", "a stool is marked where nothing stands": "有高腳椅標在沒東西的地方",
        "part of it is neither the fixture nor a stool": "有一部分不是固定設施也不是高腳椅"}
TITLES = {"format_conformance": "格式合規性", "collision_completeness": "碰撞完整性", "scene_fidelity": "場景保真度", "object_separability": "物件獨立性", "asset_conformance": "資產合規性", "semantic_labeling": "語意標註", "reconfigurability": "可重組性", "physical_plausibility": "物理合理性", "visual_completeness": "視覺完整性", "geometric_accuracy": "幾何準確度"}


def _read(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8")) if path.exists() else {}


def _kinds(counts: dict) -> str:
    return "、".join(f"{KINDS.get(k, k)} {n}" for k, n in counts.items()) or "沒有"


def found(key: str, c: dict) -> tuple[list[str], list[str]]:
    """What a condition found and what it still lacks, in words."""
    f, has, lacks = c.get("found") or {}, [], []
    if key == "format_conformance":
        has.append(f"單位 {f.get('metres_per_unit')} 公尺、{f.get('up_axis')} 軸朝上")
    elif key == "collision_completeness":
        has.append(f"站著的東西和地板都有碰撞體和標籤（{f.get('meshes')} 個網格）")
        has.append(f"導航地圖和碰撞體對不上的格子：{f.get('map_cells_with_nothing_standing', 0) + f.get('standing_with_map_free', 0)}")
        lacks.append("玻璃牆還沒另外標出")
    elif key == "scene_fidelity":
        gap, route = f.get("lidar_gap"), f.get("route")
        if f.get("built_from_a_sensor_held_in_the_hand"):
            has.append("這個場景是手機掃描建的，沒有機器人自己的光達資料；光達落差要拿真的機器人跑的一趟來考才算數，"
                       "只跟另一次手機掃描比的話不算過這一條")
        if gap:
            when = "".join(f"；{said} {gap[k]:g} 天" for k, said in (("tested_days_after_built", "考的那趟在建置之後"),
                                                                          ("yardstick_days_apart", "當尺的兩趟相隔")) if k in gap)
            d, y, most = gap["deviation_cm"], gap["yardstick_deviation_cm"], gap["deviation_max_cm"]
            has.append(f"佔據邊界偏差：平均 {d['mean_cm']} cm、第 95 百分位 {d['p95_cm']} cm"
                       f"（門檻 {most['mean_cm']:g} cm、{most['p95_cm']:g} cm；重測基準 {y['mean_cm']} cm、{y['p95_cm']} cm）。"
                       f"用沒拿來建置的那趟 {'、'.join(gap['tested_on'])} 考{when}")
            has.append(f"光達佔據差異率 {gap['share'] * 100:.2f}%（重測基準 {gap['yardstick_share'] * 100:.2f}%），正規化差異 {gap['ratio']}")
            low = f.get("low")
            if low and (low["found_cells"] or low["built_cells"]):
                d, y = low["deviation"], low["baseline"]["deviation"]
                high = f"；兩邊都有的格子高度差 {low['height_apart_cm']} cm" if low["height_apart_cm"] is not None else ""
                has.append(f"比光達矮的東西（光達那一層看不到，只報告）：實測 {low['found_cells']} 格、場景 {low['built_cells']} 格，"
                           f"邊界偏差平均 {d['mean_cm']} cm、第 95 百分位 {d['p95_cm']} cm"
                           f"（重測基準 {y['mean_cm']} cm、{y['p95_cm']} cm）{high}")
        else:
            lacks.append("佔據邊界偏差還沒量")
        if f.get("drift"):
            dr = f["drift"]
            days = f"，建置後 {dr['tested_days_after_built']:g} 天" if "tested_days_after_built" in dr else ""
            has.append(f"場景漂移（對 {dr['run']} 那一趟{days}）：佔據邊界偏差平均 {dr['deviation_cm']['mean_cm']} cm、"
                       f"第 95 百分位 {dr['deviation_cm']['p95_cm']} cm，光達佔據差異率 {dr['share'] * 100:.2f}%。"
                       "這是場地自己變了多少，不算場景的錯")
        if route:
            has.append(f"巡檢路線 {route['route']} 在場景裡跑到 {route['stops']} 站，{route['seconds']} 秒")
        else:
            lacks.append("巡檢路線還沒在場景裡跑")
    elif key == "object_separability":
        has.append(f"家具 {f.get('pieces', 0)} 件（{_kinds(f.get('kinds') or {})}），各自是一份資產")
        if f.get("area"):
            x0, y0, x1, y1 = f["area"]
            has.append(f"完整級只看 x {x0:g}～{x1:g}、y {y0:g}～{y1:g} m 這一塊；外面的 {f.get('outside_the_area', 0)} 個候選留在結構裡，不列入")
        if f.get("too_small"):
            has.append(f"{f['too_small']} 個候選不到 4 格（100 cm²），太小不判斷，留在結構裡")
        if f.get("of_the_building"):
            has.append(f"判斷成建築一部分、留在結構裡另外標出：{_kinds(f['of_the_building'])}")
        for why, n in (f.get("left_in_the_structure") or {}).items():
            lacks.append(f"{n} 個候選還留在結構裡：{LEFT.get(why, why)}")
        for what, zh in (("not_in_the_scene_as_an_asset", "場景裡沒有用資產放進去"), ("in_the_scene_but_not_listed", "場景裡有、清單沒有"),
                         ("of_no_class_of_ours", "類別不在我們的類別表")):
            if f.get(what):
                lacks.append(f"{zh}：{'、'.join(f[what])}")
    elif key == "asset_conformance":
        if "passed" in f:
            has.append(f"{f['passed']} 件通過 {f['profile']}（{f['tool']}）")
            lacks += [f"{name} 沒過：{'、'.join(why)}" for name, why in f["failed"].items()]
        else:
            lacks.append("還沒有家具可以檢查")
        lacks.append("結構沒有對應的官方 profile，還沒照能套用的條目檢查")
    elif key == "semantic_labeling":
        has.append(f"{f.get('meshes')} 個看得見的網格都有類別標籤" if not f.get("without_label")
                   else f"沒有標籤的網格：{'、'.join(f['without_label'])}")
        lacks.append("結構的類別還沒對應到公開分類（家具已帶 Wikidata 編號）")
    elif key == "reconfigurability":
        has.append(f"可以搬的家具 {f.get('can_be_moved', 0)} 件")
        has += [f"{name} 不建議搬" for name in f.get("not_advised") or {}]
        has += [f"門板 {name}：有開、關兩個位置，量到的時候是{'開' if how == 'open' else '關'}的"
                for name, how in (f.get("doors") or {}).items()]
        lacks += [f"門板 {name} 沒有開、關兩個位置" for name in f.get("doors_without_both_places") or []]
    elif key == "physical_plausibility":
        if f.get("lacking"):
            lacks += [f"{name} 缺：{'、'.join(what)}" for name, what in f["lacking"].items()]
        else:
            has.append("每件都有剛體、碰撞體、質量、摩擦（質量和摩擦是照類別估的，沒有實際秤）")
        rest = f.get("rest")
        if rest:
            has.append(f"靜置 {rest['seconds']} 秒：最多移動 {rest['moved_max_m'] * 100:.1f} cm、傾斜 {rest['leaned_max_deg']:.1f}°"
                       f"（門檻 {rest['moved_max_allowed_m'] * 100:.0f} cm、{rest['leaned_max_allowed_deg']:.0f}°）")
        else:
            lacks.append("這份場景還沒跑靜置測試")
    elif key == "visual_completeness":
        looks = f.get("looks") or {}
        if looks:
            has.append("每件都看得見、有材質")
        photo = sum(n for k, n in looks.items() if k.startswith("from a photo"))
        if photo:
            has.append(f"{photo} 件的外觀是照片生成的")
        if sum(looks.values()) - photo:
            has.append(f"{sum(looks.values()) - photo} 件的外觀還只是量到的形狀塗一個顏色")
        lacks += [f"看不見的碰撞體：{p}" for p in f.get("unseen") or []]
    elif key == "geometric_accuracy":
        got = f.get("against_measurement")
        if got:
            for name, m in got["pieces"].items():
                if m["found"] == "there" and name in f.get("only_seen_there", []):
                    has.append(f"{name}：{m['run']} 的光達看到那裡有東西；它緊靠著結構，位置和尺寸量不出來")
                elif m["found"] == "there":
                    (lacks if name in f.get("off", {}) else has).append(
                        f"{name}：對 {m['run']} 的光達，位置差 {m['place_m'] * 100:.1f} cm"
                        f"（門檻 {m.get('max_place_m', got['max_m']) * 100:.0f} cm）、尺寸差 {m['size_m'] * 100:.1f} cm"
                        f"（門檻 {m.get('max_size_m', got['max_m']) * 100:.0f} cm）")
                elif m["found"] == "not seen":
                    lacks.append(f"{name}：{'、'.join(got['runs'])} 都沒看到它的位置")
                else:
                    lacks.append(f"{name}：{m['run']} 那趟在那個位置沒量到東西，可能被搬走了")
            has.append("高度還沒有第二份量測可以比")
        else:
            lacks.append("家具的位置和尺寸還沒拿另一份量測來比（門檻 5 cm）")
        if f.get("approved"):
            has.append(f"使用者 {f['approved']} 核准")
        else:
            lacks.append("核准的是先前的建置，這一版還沒核准" if any("earlier build" in w for w in c.get("pending") or [])
                         else "還沒核准")
    return has, lacks


def _task_judged(tf: dict) -> str:
    """Whether the task-level fidelity measured is within what the spec asks (task.judged), in a sentence."""
    most = tf.get("excess_max_m")
    if not most or tf.get("result") in (None, "pending"):
        return "現場的趟數不夠算自己兩趟之間的差，還沒判定。" if most else ""
    if "path_excess_m" not in tf:
        return "有站在兩邊的結果不一致：沒過。"
    return (f"超出現場自己的部分平均 {tf['path_excess_m'] * 100:.0f} cm、最多的一站 {tf['path_excess_worst_m'] * 100:.0f} cm"
            f"（暫定門檻 {most['mean'] * 100:.0f} cm、{most['leg'] * 100:.0f} cm，而且每一站到站結果要一致）："
            f"{'過' if tf['result'] == 'pass' else '沒過'}。")


def beyond(m: dict) -> list[tuple[str, str, str, str]]:
    """The measures of fidelity beside the ten conditions, each (its group, its name, what was measured or None,
    what measuring it takes): said whether measured or not, and asked of nobody yet."""
    got, like = m.get("measured") or {}, (m["checks"].get("scene_fidelity") or {}).get("found") or {}
    c, tf, dr = got.get("content"), got.get("task_fidelity"), like.get("drift")
    cov = c and c["coverage"]
    rows = [
        ("內容完整", "覆蓋率（Coverage）", cov and f"範圍 {cov['box_m2']} m²：到得了而且掃到是空的地板 {cov['floor_m2']} m²、"
         f"有東西 {cov['box_standing_m2']} m²、從來沒掃到 {cov['box_never_seen_m2']} m²"
         f"（掃到的佔 {(1 - cov['box_never_seen_m2'] / cov['box_m2']) * 100:.0f}%）", "content 指令"),
        ("內容完整", "物件召回率與精確率（Object Recall / Precision）",
         c and c.get("objects") and f"召回率 {c['objects']['recall'] * 100:.0f}%、精確率 {c['objects']['precision'] * 100:.0f}%",
         "要有人到現場數每一類有幾件（content --counted）"),
        ("內容完整", "語意正確率（Semantic Accuracy）",
         c and c.get("semantic_accuracy") and f"{c['semantic_accuracy']['model']} 自己判，{c['semantic_accuracy']['things']} 塊裡 "
         f"{c['semantic_accuracy']['alike']} 塊跟核准的一樣", "content --model"),
        ("幾何與感測", "外觀保真度（Appearance Fidelity）", None, "要畫面層，和同位置的實拍"),
        ("幾何與感測", "感測器模型保真度（Sensor Model Fidelity）", None, "要實體機器人在玻璃、反光面前錄光達"),
        ("物理與機構", "物理參數保真度（Physical Parameter Fidelity）", None, "要現場秤重、量推動阻力"),
        ("物理與機構", "關節保真度（Articulation Fidelity）", None, "要現場量門的鉸鏈、開角"),
        ("行為", "任務保真度（Task-level Fidelity）",
         tf and f"現場 {len(tf['real_runs'])} 趟對場景 {len(tf['scene_runs'])} 趟、{tf['stops']} 站：到站一致率 {tf['goal_reach_agreement']:g}、"
         f"行程時間相關係數 {tf['traversal_time_correlation']}、場景的行程時間是現場的 {tf['traversal_time_scene_to_real']:g} 倍、"
         f"路徑偏差 {tf['path_deviation_m'] * 100:.0f} cm（現場自己兩趟之間 {tf['path_baseline_m'] * 100:.0f} cm）。"
         + _task_judged(tf) + "兩邊的導航軟體可能不同，差距裡有軟體的差", "task-fidelity 指令：同一條路線在現場和場景裡各跑幾趟"),
        ("行為", "感知一致性（Perception Consistency）", None, "要畫面層；同位置的算圖和實拍給同一個模型判讀"),
        ("行為", "機器人模型保真度（Robot Model Fidelity）", None, "要實體機器人跑一組標準動作"),
        ("時效", "場景漂移率（Scene Drift）",
         dr and f"對 {dr['run']} 那一趟：佔據邊界偏差平均 {dr['deviation_cm']['mean_cm']} cm、第 95 百分位 {dr['deviation_cm']['p95_cm']} cm", "drift 指令"),
    ]
    return rows


def _list(lines: list[str]) -> str:
    return "<ul>" + "".join(f"<li>{html.escape(s)}</li>" for s in lines) + "</ul>" if lines else ""


def write(site: Path) -> Path:
    m = _read(site / "site.json")
    listed, judged = _read(site / "pieces.json"), _read(site / "judgments.json")
    views, heights = _read(site / "views.json").get("views", {}), _read(site / "cloud.json")
    e = html.escape
    out = [f"""<!doctype html><html lang="zh-Hant"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>建置報告 {e(m['site'])}</title><style>
:root{{--bg:#f6f6f4;--card:#fff;--ink:#1c1c1a;--soft:#6b6b66;--line:#deded8;--pass:#17703f;--pending:#8a5a00;--fail:#a3261c;
--pass-bg:#e3f3e9;--pending-bg:#fbefd3;--fail-bg:#fbe4e1}}
@media (prefers-color-scheme:dark){{:root{{--bg:#161615;--card:#20201e;--ink:#ecece8;--soft:#a3a39c;--line:#34342f;--pass:#7fd3a2;
--pending:#e6b95c;--fail:#f08e84;--pass-bg:#16301f;--pending-bg:#33290f;--fail-bg:#3a1a17}}}}
*{{box-sizing:border-box}}body{{margin:0;background:var(--bg);color:var(--ink);font:16px/1.6 system-ui,"Noto Sans TC",sans-serif}}
main{{max-width:1080px;margin:0 auto;padding:24px 16px 64px}}h1{{font-size:1.7rem;margin:0 0 4px}}h2{{font-size:1.2rem;margin:36px 0 12px}}
.soft{{color:var(--soft);font-size:.9rem}}.card{{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:14px 16px}}
.tag{{display:inline-block;padding:1px 10px;border-radius:99px;font-size:.85rem;font-weight:600;white-space:nowrap}}
.pass{{color:var(--pass);background:var(--pass-bg)}}.pending{{color:var(--pending);background:var(--pending-bg)}}.fail{{color:var(--fail);background:var(--fail-bg)}}
.strip{{display:flex;flex-wrap:wrap;gap:8px;margin-top:14px}}.strip a{{text-decoration:none}}
table{{width:100%;border-collapse:collapse}}td,th{{text-align:left;vertical-align:top;padding:10px 8px;border-top:1px solid var(--line)}}
th{{font-size:.85rem;color:var(--soft);font-weight:600;border-top:0}}ul{{margin:0;padding-left:1.1em}}.lack{{color:var(--soft)}}
.grid{{display:grid;grid-template-columns:repeat(auto-fill,minmax(250px,1fr));gap:12px}}img{{max-width:100%;border-radius:6px;display:block}}
.photos{{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;margin-top:8px}}.wide{{overflow-x:auto}}code{{font-size:.85em}}
</style><main>
<h1>建置報告：{e(m['site'])}</h1>
<div class="soft">場地場景規範 {e(m['spec'])}　建置時間 {e(m['built'])}　地圖 {e((m.get('map_id') or '—')[:8])}　用的巡檢 {e('、'.join(m['runs']))}</div>
<div class="strip"><span class="tag {'pass' if m['grade'] else 'pending'}">等級：{GRADES[m['grade']]}</span>"""]
    out += [f'<a href="#{k}"><span class="tag {c["result"]}">{TITLES[k]} {RESULTS[c["result"]]}</span></a>' for k, c in m["checks"].items()]
    out.append('</div><h2>每一條的結果</h2><div class="card wide"><table><tr><th>條件</th><th>結果</th><th>量到什麼</th><th>還缺什麼</th></tr>')
    for k, c in m["checks"].items():
        has, lacks = found(k, c)
        out.append(f'<tr id="{k}"><td><b>{TITLES[k]}</b></td><td><span class="tag {c["result"]}">{RESULTS[c["result"]]}</span></td>'
                   f'<td>{_list(has)}</td><td class="lack">{_list(lacks)}</td></tr>')
    out.append("</table></div>")
    out.append('<h2>十項條件以外的保真度指標</h2><div class="soft">這些只報告量到什麼，還不判過不過；沒量的照實寫未量測。</div>'
               '<div class="card wide"><table><tr><th>類別</th><th>指標</th><th>狀況</th><th>量到什麼／要什麼才量得出來</th></tr>')
    for group, name, measured, takes in beyond(m):
        out.append(f'<tr><td>{group}</td><td><b>{e(name)}</b></td><td><span class="tag {"pass" if measured else "pending"}">'
                   f'{"已量" if measured else "未量測"}</span></td><td{"" if measured else " class=lack"}>{e(measured or takes)}</td></tr>')
    out.append("</table></div>")
    tf = (m.get("measured") or {}).get("task_fidelity")
    if tf:
        out.append('<h2>任務保真度：逐站</h2><div class="card wide"><table><tr><th>站</th><th>現場到站</th><th>場景到站</th><th>現場行程（秒）</th>'
                   '<th>場景行程（秒）</th><th>路徑偏差</th><th>現場自己兩趟之間</th><th>現場停在離目標</th><th>場景停在離目標</th></tr>')
        cm = lambda v: "—" if v is None else f"{v * 100:.0f} cm"
        for r in tf["by_stop"]:
            out.append(f"<tr><td>{e(r['name'])}</td><td>{r['real_reached']}</td><td>{r['scene_reached']}</td>"
                       f"<td>{r['real_seconds']} ± {r['real_seconds_sd']}</td><td>{r['scene_seconds']}</td><td>{cm(r['path_deviation_m'])}</td>"
                       f"<td>{cm(r['path_baseline_m'])}</td><td>{cm(r['real_ends_short_m'])}</td><td>{cm(r['scene_ends_short_m'])}</td></tr>")
        out.append(f'</table><div class="soft">到站：這一段結束時離停靠點 {tf["within_m"]:g} m 以內，兩邊同一個標準。</div></div>')
    if "object_separability" not in m["checks"]:
        out.append('<p class="soft">完整級的條件還沒檢查（<code>python -m site_twin check</code>）。</p>')

    if listed.get("pieces"):
        out.append('<h2>家具</h2><div class="grid">')
        for p in listed["pieces"]:
            thumb = Path(p["asset"]).parent / ".thumbs" / "256x256" / (Path(p["asset"]).name + ".png")
            move = "可以搬" if p.get("move") == "ok" else "不建議搬"
            out.append(f'<div class="card"><img src="{e(str(thumb))}" width="128" alt=""><b>{e(p["name"])}</b>　{KINDS.get(p["kind"], p["kind"])}'
                       f'<div class="soft">長 {p["length"]:.2f}、寬 {p["width"]:.2f}、高 {p["height"]:.2f} m；位置 ({p["x"]:.2f}, {p["y"]:.2f})<br>'
                       f'質量約 {p.get("mass_kg", "?")} kg（估的）；{move}</div></div>')
        out.append("</div>")

    if judged.get("candidates"):
        out.append(f'<h2>判斷</h2><div class="soft">{e(judged.get("judged", ""))}　{e(judged.get("by", ""))}。'
                   "照片上的人都先遮掉，外框是候選在地上的範圍。</div>")
        for cid, j in judged["candidates"].items():
            h = (heights.get("candidates") or {}).get(cid, {})
            high = f"點雲量到高 {h['height_m']:.2f} m（{h['points']} 點）" if h.get("enough") else "點雲的點不夠，沒量到高度"
            what = "＋".join(KINDS.get(w, w) for w in j["what"]) + ("（要拆開）" if j.get("split") else "")
            shots = "".join(f'<a href="{e(v["file"])}"><img src="{e(v["file"])}" alt=""></a>'
                            for v in views.get(cid, []))
            out.append(f'<div class="card" style="margin-top:12px"><b>{cid}</b>　{what}　<span class="soft">{SURE.get(j.get("sure"), "")}；{high}</span>'
                       f'<div>{e(j.get("note", ""))}</div><div class="photos">{shots}</div></div>')

    pictures = [(f, t) for f, t in (("candidates.png", "切出來的候選（地圖上）"), ("heights.png", "深度點雲量到的高度（藍是地板，紅是 2 m）"))
                if (site / f).exists()]
    if pictures:
        out.append('<h2>量測圖</h2><div class="grid" style="grid-template-columns:repeat(auto-fill,minmax(420px,1fr))">')
        out += [f'<div class="card"><a href="{f}"><img src="{f}" alt=""></a><div class="soft">{t}</div></div>' for f, t in pictures]
        out.append("</div>")

    scenes = sorted((site / "scenes").glob("*/scene.json")) if (site / "scenes").exists() else []
    if scenes:
        out.append('<h2>場景</h2><div class="card wide"><table><tr><th>場景</th><th>家具</th><th>搬動</th><th>靜置測試</th></tr>')
        for path in scenes:
            s = _read(path)
            rest = s.get("rest")
            out.append(f'<tr><td><b>{e(s["scene"])}</b></td><td>{s["pieces"]} 件</td><td>搬了 {s["moved"]} 件、拿掉 {s["taken_out"]} 件</td>'
                       + (f'<td><span class="tag {rest["result"]}">{RESULTS[rest["result"]]}</span></td>' if rest else '<td class="lack">還沒跑</td>')
                       + "</tr>")
        out.append("</table></div>")
    out.append("</main></html>")
    path = site / "report.html"
    path.write_text("\n".join(out), encoding="utf-8")
    (site / "report.en.html").write_text(plain(site, m, listed), encoding="utf-8")
    return path


EN_TITLES = {"format_conformance": "Format Conformance", "collision_completeness": "Collision Completeness", "scene_fidelity": "Scene Fidelity", "object_separability": "Object Separability", "asset_conformance": "Asset Conformance", "semantic_labeling": "Semantic Labeling", "reconfigurability": "Reconfigurability", "physical_plausibility": "Physical Plausibility", "visual_completeness": "Visual Completeness", "geometric_accuracy": "Geometric Accuracy"}
EN_GRADES = {"full": "full", "navigation": "navigation", "overhead": "overhead (a scan held in the hand: what is low or under a top is not seen)",
             None: "none yet"}


def _said(v, depth: int = 0) -> str:
    """What a check found, as it is kept (site.json), laid out to be read: no sentence is made of it."""
    e = html.escape
    if isinstance(v, dict):
        if not v:
            return "none"
        if depth > 1 or len(v) > 14:
            return f"{len(v)} entries" if len(v) > 14 else e(json.dumps(v, ensure_ascii=False))
        return "<ul>" + "".join(f"<li><b>{e(str(k).replace('_', ' '))}</b>: {_said(x, depth + 1)}</li>" for k, x in v.items()) + "</ul>"
    if isinstance(v, list):
        return e(", ".join(str(x) for x in v[:12]) + (f", and {len(v) - 12} more" if len(v) > 12 else "")) or "none"
    return e(str(v))


def plain(site: Path, m: dict, listed: dict) -> str:
    """The report in English: the same findings as they are kept, each condition's result, the pieces, the scenes."""
    e = html.escape
    out = [f"""<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Build report {e(m['site'])}</title><style>
body{{margin:0;background:#f6f6f4;color:#1c1c1a;font:16px/1.55 system-ui,sans-serif}}main{{max-width:1080px;margin:0 auto;padding:24px 16px 64px}}
h1{{font-size:1.6rem;margin:0 0 4px}}h2{{font-size:1.15rem;margin:32px 0 10px}}.soft{{color:#6b6b66;font-size:.9rem}}
table{{width:100%;border-collapse:collapse;background:#fff}}td,th{{text-align:left;vertical-align:top;padding:8px;border-top:1px solid #deded8}}
th{{font-size:.85rem;color:#6b6b66}}ul{{margin:0;padding-left:1.1em}}.pass{{color:#17703f}}.pending{{color:#8a5a00}}.fail{{color:#a3261c}}
@media (prefers-color-scheme:dark){{body{{background:#161615;color:#ecece8}}table{{background:#20201e}}td,th{{border-color:#34342f}}}}
</style><main><h1>Build report: {e(m['site'])}</h1>
<div class="soft">Site Scene Spec {e(str(m['spec']))} · built {e(m['built'])} · from runs {e(', '.join(m['runs']))} ·
<a href="report.html">the same in Chinese, in sentences, with the photos things were judged from</a></div>
<p><b>Grade: {EN_GRADES[m['grade']]}</b></p>
<h2>Each condition</h2><table><tr><th>Condition</th><th>Result</th><th>Found</th><th>Still wanting</th></tr>"""]
    for k, c in m["checks"].items():
        wanting = "".join(f"<li>{e(w)}</li>" for w in c.get("pending") or [])
        out.append(f'<tr><td><b>{EN_TITLES[k]}</b></td><td class="{c["result"]}"><b>{c["result"]}</b></td>'
                   f'<td>{_said(c.get("found") or {})}</td><td>{"<ul>" + wanting + "</ul>" if wanting else ""}</td></tr>')
    out.append("</table>")
    if listed.get("pieces"):
        out.append("<h2>Pieces</h2><table><tr><th>Name</th><th>Class</th><th>Length, width, height (m)</th><th>At (x, y)</th><th>Mass (kg, estimated)</th><th>May be moved</th></tr>")
        out += [f'<tr><td>{e(p["name"])}</td><td>{e(p["kind"])}</td><td>{p["length"]:.2f}, {p["width"]:.2f}, {p["height"]:.2f}</td>'
                f'<td>{p["x"]:.2f}, {p["y"]:.2f}</td><td>{p.get("mass_kg", "?")}</td><td>{e(str(p.get("move", "")))}</td></tr>' for p in listed["pieces"]]
        out.append("</table>")
    scenes = sorted((site / "scenes").glob("*/scene.json")) if (site / "scenes").exists() else []
    if scenes:
        out.append("<h2>Scenes</h2><table><tr><th>Scene</th><th>Pieces</th><th>Moved, taken out</th><th>Rest test</th></tr>")
        for path in scenes:
            sc = _read(path)
            rest = sc.get("rest")
            out.append(f'<tr><td>{e(sc["scene"])}</td><td>{sc["pieces"]}</td><td>{sc["moved"]}, {sc["taken_out"]}</td>'
                       f'<td class="{rest["result"] if rest else "pending"}">{rest["result"] if rest else "not run"}</td></tr>')
        out.append("</table>")
    out.append("</main></html>")
    return "\n".join(out)
